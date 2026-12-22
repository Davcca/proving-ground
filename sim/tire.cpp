#include "model.hpp"
#include "weather.hpp"
#include "structure.hpp"
#include "arch.hpp"
namespace pg {
using namespace spec;
double pressure(double kg,double c,double volume){return max(0.,(kg*airR*(c+273.15)/volume-atmosphere)*.001);}
double gasMass(double kPa,double c,double volume){return (kPa*1000+atmosphere)*volume/(airR*(c+273.15));}
double tireVolume(double deflection){return volume*(1-.76*clamp(deflection,0.,.10));}
namespace {
struct Foot {
    double depth,rollOff;
    V n,point;
    Surface surface;
    int plate=-1;
    V motion{};
    int shuttle=-1,rotor=-1;
};
// The vertical face contacts the sidewall below the tread shoulder before a
// rim can reach the top. Only the shoulder below the upper ledge is loaded.
void sidewall(const Road& road,V center,V axis,V vel,V omega,Corner& w,HubLoad& h,const M& R){
    int sideSign=1;
    double x=road.curbX,y=0,height=road.curbHeight,slope=road.curbAngle;
    if(testSite(road)){
        x=1123;
        if(abs(center.y-390)<3){y=390;height=leftCurb(road);slope=.152;}
        else if(abs(center.y-350)<3){y=350;height=.15;slope=.241;}
        else return;
    }else if(road.layout==Fixture::RightStrike)sideSign=-1;
    else if(road.layout!=Fixture::LeftStrike)return;
    double along=center.x-x;
    if(along<-.1||along>4.6)return;
    V n=unit(V{-slope,-double(sideSign),0});
    double gap=dot(n,center-V{x,y+sideSign*1.27,0});
    double reach=.113*abs(dot(n,axis));
    double z=height*smooth(0,.06,along)*smooth(4.6,4.14,along);
    double overlap=z-(center.z-w.rad);
    if(gap<=-.016||gap>=reach||overlap<.018)return;
    V offset=-n*reach+Z*clamp(z-.018-center.z,-w.rad+.008,-.035);
    V speed=vel+cross(omega+axis*w.omega,offset);
    double closing=max(0.,-dot(n,speed));
    double penetration=min(.075,reach-gap);
    double support=smooth(.018,.096,overlap)*smooth(-.016,.055,gap)*smooth(.0,.012,penetration);
    double hard=smooth(.105,.156,overlap);
    double fn=support*(penetration*(178000+hard*377000)+closing*(1350+hard*1250));
    V slide=reject(speed,n);
    V F=n*fn-slide*(.27*fn/sqrt(norm2(slide)+.2));
    h.obstacle+=R.inv(F);
    if(fn>0)h.closing=max(h.closing,closing);
    w.force+=F;h.moment+=R.inv(cross(offset,F));h.spinTorque+=dot(axis,cross(offset,F));
    w.slipPower+=max(0.,-dot(slide,F));
    w.impact=max(w.impact,fn);
}
struct Terrain {
    const Road& r;
    bool flat=true,linear=false;
    V n=Z;
    double h0=0;
    V p{};
    double gap=0.,across=0.;
    bool track=false;
    const tilt::Bank* bridge=nullptr;
    const soil::Bed* loose=nullptr;
    double height(V q)const{return loose?loose->height(r,q):elevation(r,q);}
    explicit Terrain(const Road& road,V center,V axle,const tilt::Bank& bank):r(road),p(center){
        if(bank.near(r,center,.62)&&bank.present(center,.62)){
            bridge=&bank;
            tilt::Contact a;
            if(bank.query(center,.55,a)&&a.face&&a.gap<=center.z&&abs(dot(axle,a.normal))<.72)n=a.normal;
            return;
        }
        if(arch::near(r,center,.52)){
            arch::SurfacePoint a;
            // Keep the ordinary pavement below the raised deck. While
            // inside its width, the face normal follows the road even
            // when the car has gone past vertical.
            if(arch::query(center,.520,a)&&a.face&&a.gap<=center.z&&
               abs(dot(axle,a.normal))<.72){
                track=true;gap=a.gap;n=a.normal;across=a.offset;
                return;
            }
        }
        if(onSite(r)) {
            if(r.track.near(center,.67)){flat=false;return;}
            if(!original(r)&&beyond(center)){
                flat=false;linear=true;n=roadNormal(r,center);h0=elevation(r,center);
            }
            int influences=0;
            for(int idx:terrainFor(r).localFeatures(center.x,center.y)){
                const auto& f=terrainFor(r).features[idx];
                if(abs(center.y-f.y)>.5*f.width+.55 ||abs(center.x-f.x-f.length*.5)>f.length*.5+abs(f.diagonal)*f.width*.5+.55)continue;
                flat=false;
                // The center plane is sufficient on one smooth grade.
                // Superposed crests or rock ledges need the full tire arc.
                if(++influences>1&&!original(r)){linear=false;break;}
                if((f.type==Feature::Grade||f.type==Feature::Bank)&&abs(center.y-f.y)<.5*f.width-f.spacing-.65){
                    linear=true;n=roadNormal(r,center);h0=elevation(r,center);
                }
            }
        } else if(r.layout==Fixture::Incline){
            flat=false;linear=true;n=unit({-r.grade,0,1});h0=r.grade*center.x;
        } else if(r.layout==Fixture::BothBump||r.layout==Fixture::LeftBump)flat=abs(center.x-10.5)>1;
        else if(r.layout==Fixture::LeftStrike||r.layout==Fixture::RightStrike) flat=abs(center.x-r.curbX-2.3)>2.85;
    }
    Foot patch(V center,V dir,V axial,double rad,double offset)const{
        V sample=center+axial*offset;
        V normal=n;
        double height=0,lead=0,depth=0;
        if(bridge){
            // The rails can pitch independently. At a lip or side edge
            // some bands may still be on pavement (or beyond the edge).
            tilt::Contact a;
            double level=rad-center.z-.44*offset*axial.z;
            if(bridge->query(sample,.53,a)&&a.face&&abs(dot(axial,a.normal))<.72){
                depth=rad-a.gap+.56*offset*dot(axial,a.normal);
                if(depth>=level){
                    V at=sample-a.normal*(rad-clamp(depth,0.,.14));
                    return {depth,0.,a.normal,at,Surface::Concrete,a.plate,bridge->velocity(a.plate,at)};
                }
            }
            return {level,0.,Z,sample-Z*(rad-clamp(level,0.,.14)),baseSurfaceAt(r,sample)};
        }
        if(track){
            double h=gap;
            if(abs(across)>arch::half-.132){
                // Let each tread band unload as it goes past the edge.
                // The exposed side of the girder uses the rim law.
                arch::SurfacePoint q;
                if(!arch::query(sample,.53,q)||!q.face||dot(q.normal,n)<.6)
                    return {0.,0.,n,sample-n*rad,Surface::Dry};
                h=q.gap-offset*dot(axial,n);
                normal=q.normal;
            }
            depth=rad-h-.44*offset*dot(axial,normal);
            return {depth,0.,normal,sample-normal*(rad-clamp(depth,0.,.14)),Surface::Dry};
        }
        if(flat || linear){
            depth=rad-dot(center-p,n)-(p.z-h0)*n.z-.44*offset*dot(axial,n);
        } else {
            // Roller envelope along the leading and trailing arc. Lateral edge
            // gradients use the shoulder width, not an infinitesimal step.
            V l=left(dir);
            double best=-1e9,bestH=0,bestU=0,weight=0;
            // Blend adjacent support points in a narrow compliant band.
            constexpr int samples=20;
            double values[samples+1],heights[samples+1];
            for(int k=0;k<=samples;k++){
                double u=(k-samples*.5)*.027;
                double z=this->height(sample+dir*u);
                heights[k]=z;values[k]=z+sqrt(max(0.,sq(rad)-sq(u)));
                best=max(best,values[k]);
            }
            double blend=.0022;
            for(int k=0;k<=samples;k++){
                double c=sat(1+(values[k]-best)/blend);
                double w=c*c;
                bestU+=w*(k-samples*.5)*.027;bestH+=w*heights[k];weight+=w;
            }
            lead=bestU/weight;height=bestH/weight;
            auto edge=sample+dir*lead;
            double lateral=(this->height(edge+l*.048)-this->height(edge-l*.048))/.096;
            double slope=lead/sqrt(max(.0025,sq(rad)-sq(lead)));
            normal=unit(Z-dir*slope-l*clamp(lateral,-1.7,1.7));
            depth=(best-center.z-.44*offset*axial.z)*normal.z;
            // Correct the discrete envelope on near-planar bands.
            if(abs(lead)<.001 && abs(height)<1e-10 && best<=rad+.00001)normal=unit(Z-l*lateral);
        }
        V point=sample-normal*(rad-clamp(depth,0.,.14));
        return {depth,lead,normal,point,baseSurfaceAt(r,point)};
    }
};
double curve(double u,double water){
    if(u<=1)return u*(2-u);
    double d=u-1;
    return 1-(.135+.092*water)*d*d/(.78+d*d);
}
double bristle(double x,double slip,double speed,double length,double dt){
    // Backward Euler transport. At rest the carcass stores shear without a
    // division by vehicle speed. High slip renews the contact faster.
    return (x+slip*dt)/(1+speed*dt/length);
}
// At walking speed there is little renewal of the contact patch. A
// rolling relaxation length is far too much recoverable elastic travel
// for a locked tread block. Return the state to the friction ellipse
// and let the rest of the displacement slide. The same rule acts in
// both directions, for every band, with or without a brake command.
void adhesion(Band& b,const Corner& w,double sx,double sy,double lx,double ly,
              double stiffness,double mixIn,double wet,double& fx,double& fy){
    // Continue the small-slip slopes of the dry rolling brush. Surface
    // friction limits the load before slip, not the rubber stiffness.
    const double peak=material(Surface::Dry).peakSlip*rubber::peakScale(w.compound,b.surface,b.depth);
    const double hx=lx*peak/(2.*stiffness);
    const double hy=ly*(.82*peak+.039)/(2.*stiffness);
    double slip=sqrt(sq(sx)+sq(sy));
    double limit=b.mu*(1.-(.135+.092*wet)*smooth(.03,.46,slip));
    double elastic=sqrt(sq(b.sx/hx)+sq(b.sy/hy));
    double envelope=mix(sqrt(sq(.52*lx/hx)+sq(.62*ly/hy)),limit,mixIn);
    if(elastic>envelope&&elastic>0.){
        b.sx*=envelope/elastic;
        b.sy*=envelope/elastic;
    }
    // A free wheel can unload the longitudinal spring through spin.
    // A braked wheel at rest carries a share of the car instead. Blend
    // the two damping coefficients according to speed and brake reserve.
    double clamped=smooth(.09,.006,abs(w.re*w.omega))*smooth(10.,290.,w.brake.actual-abs(w.drive));
    double rollingMass=min(1.,wheelI*gravity/(sq(w.re)*max(w.load,1.)));
    double tx=2.*sqrt(hx/gravity)*mix(.63*sqrt(rollingMass),.79,clamped);
    double ty=1.45*sqrt(hy/gravity);
    double qx=(b.sx+tx*sx)/hx,qy=(b.sy+ty*sy)/hy;
    double force=b.load*min(1.,limit/max(1.e-12,sqrt(sq(qx)+sq(qy))));
    fx=mix(fx,qx*force,mixIn);
    fy=mix(fy,qy*force,mixIn);
}
}
// A rolling start on a mountain road can straddle a crest or a pair
// of ruts. Fit the chassis to the four loaded tire planes, not the
// tangent under the rear axle. The diagonal component that a rigid
// plane cannot follow goes into suspension travel. There is no warm-up
// time, driver input, or hidden distance before the first recorded tick.
void Car::placeOnRoad(V rear,double yaw,double v){
    place(rear,yaw,v);
    auto& a=state;
    const auto& road=spec.road;
    auto& body=a.body;
    const V speed=body.r.inv(a.v);
    for(int pass=0;pass<=5;pass++){
        double lift[4]{};
        for(int i=0;i<4;i++){
            auto& w=a.wheels[i];
            auto g=geometry(w,i,0.);
            V c=hub(i),axis=body.r*rz(g.yaw)*rx(-side(i)*g.camber)*Y;
            V dir=unit((body.r*heading(g.yaw)).flat(),X);
            Terrain ground(road,c,axis,a.bridges);
            w.angle=g.yaw;w.camber=g.camber;
            w.normal={};w.contact={};
            for(int j=-1;j<=1;j++){
                auto f=ground.patch(c,dir,axis,w.rad,j*.0775);
                auto surface=weather::apply(road.weather,f.surface,f.point,f.n.z<.995).type;
                if(!j)w.material=surface;
                double amount=j?.32:.36;
                double deflection=w.compression*(1.+material(surface).compliance);
                lift[i]+=amount*(f.depth-deflection)/max(f.n.z,.6);
                w.normal+=f.n*amount;
                w.contact+=f.point*amount;
            }
            w.normal=unit(w.normal,Z);
        }
        if(pass==5)break;
        double front=.5*(lift[0]+lift[1]),back=.5*(lift[2]+lift[3]);
        double roll=.5*(lift[0]+lift[2]-lift[1]-lift[3])/track;
        double twist=.25*(lift[0]-lift[1]-lift[2]+lift[3]);
        double up=max(body.r.c.z,.7);
        // Keep the rear axle at the recorded split in plan view.
        V old=frame().p;
        body.r=body.r*ry((back-front)/(base*up))*rx(roll/up);
        body.p+=old-frame().p+Z*back;
        for(int i=0;i<4;i++)a.wheels[i].q+=(i==0||i==3?1.:-1.)*twist/up;
    }
    a.v=body.r*speed;
}
void tireContact(Car& car,int i,const Kinematics& g,HubLoad& h,double dt){
    auto& a=car.state;auto& w=a.wheels[i];auto& t=w.tire;
    h.arm=g.arm;
    const auto& road=car.spec.road;
    const M R=a.body.r;
    const V c=a.body.p+R*h.r;
    V forward=R*heading(g.yaw),axis=R*rz(g.yaw)*rx(-side(i)*g.camber)*Y;
    V dir=unit(forward.flat(),unit(cross(axis,Z),X));
    V platform=Platform::at(car.spec,a).velocity;
    V velocity=R*h.vel-platform;
    Terrain terrain(road,c,axis,a.bridges);
    if(road.track.near(c,.67)&&soil::uses(road.track))terrain.loose=&a.soil;
    int sector=Tire::sectorAt(w.phase);
    double gas=clamp(t.kPa/290,0.,1.65);
    double rad=radius-car.spec.load.lostRubber()-t.flats[sector]+t.runout*sin(w.phase)-.029*sq(max(0.,1-gas));
    w.rad=rad;
    if(w.form.stroke>0.){
        V n=unit(reject(terrain.track||terrain.bridge?terrain.n:Z,axis),Z);
        V strain=w.form.strain(ortho(forward,axis)*ry(w.phase));
        rad=max(.135,-dot(foldedSupport(axis,rad,n,strain),n));
    }
    double stiff=tireK*(.224+.776*std::pow(gas,.79));
    double load=0,depth=0;
    V normal{},p{},ground{};
    Foot patches[3]{};
    bool translating=false;
    double maxLoad=-1;
    for(int k=0;k<3;k++){
        auto& b=t.band[k];
        double offset=side(i)*(k-1)*.0775;
        auto& ft=patches[k]=terrain.patch(c,dir,axis,rad+clamp(b.depth-car.spec.load.tread(),-.007,0.),offset);
        if(road.track.enabled){
            ft.shuttle=kick::slot(road.track,ft.point);
            if(ft.shuttle>=0){
                auto slide=a.shuttles.read(road.track,ft.shuttle,a.clock);
                ft.motion.y=slide.speed;
                ft.surface=road.track.bays[ft.shuttle].material(ft.point.y-builder::center-slide.offset);
                translating=true;
            }else if((ft.rotor=rollers::slot(road.track,ft.point))>=0){
                ft.motion.x=a.drums.velocity(ft.rotor);
                translating=true;
            }
        }
        b.film=0.f;
        if(road.weather!=Weather::Clear){
            auto cover=weather::apply(road.weather,ft.surface,ft.point,terrain.track||ft.plate>=0||ft.n.z<.995);
            ft.surface=cover.type;b.film=cover.film;
        }
        b.surface=ft.surface;
        const auto& mat=material(ft.surface);
        double z=max(0.,ft.depth);
        double vn=dot(ft.plate>=0?velocity-ft.motion:velocity,ft.n);
        double damping=(570+700*mat.compliance)*smooth(0,.004,z);
        double rimDepth=max(0.,z-(rad-rim-.009));
        double footprint=(k==1?.36+.13*(gas-1):.32-.065*(gas-1));
        double f=z*stiff/(1+mat.compliance)+sq(max(0.,z-.031))*1.12e6;
        f+=rimDepth*2.15e6;
        f-=(damping+6500*smooth(0,.009,rimDepth))*vn;
        b.load=z>0?clamp(f,0.,250000.)*footprint:0;
        if(ft.shuttle>=0)a.shuttles.contact(ft.shuttle,i,b.load,velocity.x,a.clock);
        if(ft.plate>=0||ft.shuttle>=0||ft.rotor>=0)ground+=ft.motion*b.load;
        load+=b.load;normal+=ft.n*b.load;p+=ft.point*b.load;
        if(b.load>maxLoad){w.material=b.surface;maxLoad=b.load;}
        depth+=z*footprint;
    }
    w.compression=depth;
    w.load=load;
    w.re=clamp(rad-.37*depth,min(rim,rad),rad);
    w.impact=max(w.impact*std::exp(-dt*20),max(0.,load-2*curbN));
    w.lastComp=depth;
    w.normal=load>0?unit(normal,Z):Z;
    w.contact=load>0?p/load:c-Z*rad;
    w.fx=w.fy=w.grip=w.align=w.steerTorque=w.slipPower=t.rollingW=0;
    w.force={};
    V x=unit(cross(axis,w.normal),dir),y=cross(w.normal,x);
    V omega=R*(a.w+Z*w.steerV);
    V atPatch=velocity+cross(omega,w.contact-c);
    if((terrain.bridge||translating)&&load>0.)atPatch-=ground/load;
    double vx=dot(atPatch,x),vy=dot(atPatch,y);
    w.surfaceSpeed=vx;w.sideSpeed=vy;
    double speed=abs(vx),belt=w.omega*w.re;
    double adhesionShare=smooth(2.1,.4,max({speed,abs(belt),abs(vy)}));
    w.slip=(belt-vx)/max(1.25,speed);
    w.alpha=std::atan2(vy,max(.4,speed));
    double rolling=0,wet=0,gravel=0;
    double coefficient=0.;
    double trail=.049*smooth(.0,.018,depth);
    for(int k=0;k<3;k++){
        auto& b=t.band[k];
        auto mat=material(b.surface);
        // Keep a continuous dry-to-pool transition across the three
        // contact bands, even when the displayed material name changes.
        if(b.film>0.f){
            const auto& wet=material(Surface::Wet);const auto& pond=material(Surface::Water);
            double fill=sat((b.waterMM()-wet.waterMM)/(pond.waterMM-wet.waterMM));
            mat.friction=mix(wet.friction,pond.friction,fill);
            mat.resistance=mix(wet.resistance,pond.resistance,fill);
            mat.peakSlip=mix(wet.peakSlip,pond.peakSlip,fill);
            mat.wet=mix(wet.wet,pond.wet,fill);
        }
        if(terrain.loose)terrain.loose->condition(road,patches[k].point,mat);
        if(b.load<.01){
            b.sx*=std::exp(-dt*72);b.sy*=std::exp(-dt*72);
            b.slipW=b.fx=b.fy=b.mu=0;continue;
        }
        double share=b.load/load;
        wet+=mat.wet*share;gravel+=sat(mat.compliance*5)*share;
        double mu=b.coefficient(mat,w.compound,speed,gas,load,t.dirt,car.spec.grip,norm2(car.spec.carrier)>0);
        b.mu=mu;
        double limit=mu*b.load;
        w.grip+=limit;
        auto& ft=patches[k];
        V tx=unit(cross(axis,ft.n),x),ty=cross(ft.n,tx);
        V local=velocity+cross(omega,ft.point-c);
        if(ft.plate>=0||ft.shuttle>=0||ft.rotor>=0)local-=ft.motion;
        double sx=belt-dot(local,tx),sy=-dot(local,ty);
        double camber=-dot(axis,ft.n);
        double relaxed=max(speed,abs(sx)*.37);
        double flex=clamp(.65+.35*load/curbN,.7,1.4)*clamp(1.12-.12*gas,.8,1.2);
        double lx=.205*flex,ly=.285*flex;
        b.sx=clamp(bristle(b.sx,sx,relaxed,lx,dt),-.52*lx,.52*lx);
        b.sy=clamp(bristle(b.sy,sy+.051*camber*speed,max(relaxed,.41*abs(sy)),ly,dt),-.62*ly,.62*ly);
        double stiffness=clamp(gas*.34+.66,.55,1.1)*car.spec.stiffness;
        double peak=mat.peakSlip*rubber::peakScale(w.compound,b.surface,b.depth);
        double damping=.0038/(1+.24*speed);
        double ux=stiffness*(b.sx+damping*sx)/(lx*peak);
        double uy=stiffness*(b.sy+damping*sy)/(ly*(peak*.82+.039));
        double used=sqrt(ux*ux+uy*uy);
        double factor=limit*(used>1e-10?curve(used,mat.wet)/used:2);
        double fx=ux*factor,fy=uy*factor;
        if(adhesionShare>0.)adhesion(b,w,sx,sy,lx,ly,stiffness,adhesionShare,mat.wet,fx,fy);
        double rr=mat.resistance*(1+.00018*speed*speed)*(1+.9*sq(1-gas)+3*max(0.,.7-gas));
        rr*=rubber::drag(w.compound,b.surface);
        if(terrain.loose)coefficient+=rr*share;
        double rollingForce=rr*b.load*std::tanh(belt*2.8);
        double fluid=b.waterMM()*.027*speed*vx*share;
        rolling+=rollingForce;
        b.fx=fx;b.fy=fy;
        b.slipW=max(0.,fx*sx+fy*sy);
        w.slipPower+=b.slipW;
        t.rollingW+=abs(rollingForce*belt);
        double align=-fy*trail/(1+1.62*sq(used));
        V F=ft.n*b.load+tx*(fx-fluid)+ty*fy;
        if(ft.plate>=0){
            a.bridges.react(ft.plate,ft.point,F*dt);
            a.roadWork+=dt*dot(F,ft.motion);
        }else if(ft.rotor>=0){
            a.drums.react(ft.rotor,F.x*dt);
            a.roadWork+=F.x*dt*ft.motion.x;
        }else if(ft.shuttle>=0&&ft.motion.y!=0.){
            a.shuttles.react(ft.shuttle,i,F.y*dt,ft.motion.y);
            a.roadWork+=F.y*dt*ft.motion.y;
        }
        // The obstacle normal can load a steering link directly. On a
        // continuous surface all lateral support is through the tire patch.
        // The virtual plane carries the ordinary part of the vertical load.
        V edge=reject(ft.n,terrain.n)*b.load;
        if(norm2(edge)>1){
            h.obstacle+=R.inv(edge);
            h.closing=max(h.closing,-dot(velocity,ft.n));
        }
        V lever=ft.point-c;
        w.force+=F;w.align+=align;
        h.moment+=R.inv(cross(lever,F)+ft.n*align);
        h.spinTorque+=dot(axis,cross(lever,ft.n*b.load))-fx*w.re;
        w.fx+=fx;w.fy+=fy;
    }
    if(terrain.loose)a.soil.tires[i].loss=float(coefficient);
    w.trail=trail;
    h.spinTorque-=rolling*w.re;
    h.moment-=R.inv(axis)*(rolling*w.re);
    sidewall(road,c,axis,velocity,omega,w,h,R);
    if(norm2(platform)>0.)a.roadWork+=dt*dot(w.force,platform);
    // Downward landings and rim bottoming can also overload a corner.
    if(load>2.65*curbN){
        h.obstacle+=R.inv(terrain.n)*(load-2.65*curbN);
        h.closing=max(h.closing,-dot(velocity,terrain.n));
    }
    h.force+=R.inv(w.force);
    w.steerTorque=w.align-w.fy*.029-w.fx*side(i)*.012;
    t.water=relax(t.water,wet,wet>t.water?8:.4,dt);
    t.dirt=relax(t.dirt,gravel,gravel>t.dirt?.88:.035+wet,dt);
}
void updateThermal(Car& car,int i,double dt){
    auto& w=car.state.wheels[i];auto& t=w.tire;auto& brake=w.brake;
    auto& road=car.spec.road;
    double speed=abs(w.surfaceSpeed);
    double carcass=t.rollingW*.69;
    double out=0,in=carcass;
    int sector=Tire::sectorAt(w.phase);
    double locked=smooth(.6,.95,abs(w.slip))*smooth(6,1,abs(w.omega));
    for(int k=0;k<3;k++){
        auto& b=t.band[k];const auto& m=material(b.surface);
        double contact=sat(b.load/1300);
        double heat=b.slipW*(.54-.16*m.wet)+.073*t.rollingW;
        double sink=(b.skin-road.air)*(4.2+1.1*sqrt(speed))+
                    (b.skin-road.pavement)*(7+66*m.wet+8*b.waterMM())*contact;
        double into=(b.skin-t.carcass)*25;
        b.skin+=dt*(heat-sink-into)/1530;
        in+=heat;out+=sink;carcass+=into;
        double loss=b.slipW*dt*1.45e-11*(1+.025*max(0.,b.skin-74));
        loss*=rubber::erosion(w.compound,b.surface,b.skin);
        b.depth=max(0.,b.depth-loss);
        t.totalWear+=loss/3;
        t.flats[sector]=min(.009,t.flats[sector]+loss*locked*12);
    }
    double rimHeat=(brake.rotor-t.rimC)*10;
    double hGas=16*(t.carcass-t.gas),hRim=6*(t.gas-t.rimC),hBead=11*(t.carcass-t.rimC);
    double rimOut=(11+.75*speed)*(t.rimC-road.air),rubberOut=(4+.26*speed)*(t.carcass-road.air);
    t.carcass+=dt*(carcass-hGas-hBead-rubberOut)/11850;
    t.gas+=dt*(hGas-hRim)/max(24.,t.mass*718);
    t.rimC+=dt*(rimHeat+hRim+hBead-rimOut)/10400;
    t.heatIn+=dt*(in+rimHeat);t.heatOut+=dt*(out+rubberOut+rimOut);
    double flow=t.outflow();
    double vol=tireVolume(w.compression);
    // A leaky tire can vent to atmosphere. Unloading the wheel on
    // the same step must never add mass through the pressure floor.
    if(flow>0)t.mass=min(t.mass,max(gasMass(0,t.gas,vol),t.mass-dt*flow));
    t.kPa=pressure(t.mass,t.gas,vol);
    double padToDisc=59*(brake.pad-brake.rotor);
    double wet=material(w.material).wet;
    brake.wet=clamp(brake.wet+dt*(wet*.22-(.2+brake.pressure*6+.005*max(0.,brake.rotor-50))*brake.wet),0.,1.);
    double discCooling=(22+2.7*speed+88*brake.wet)*(brake.rotor-road.air);
    brake.rotor+=dt*(brake.frictionW*.87+padToDisc-rimHeat-discCooling)/(front(i)?4490:3970);
    brake.pad+=dt*(brake.frictionW*.13-padToDisc-7*(brake.pad-road.air))/644;
    brake.heat+=brake.frictionW*dt;
    w.damperC+=dt*(w.damperW-(8+.55*speed)*(w.damperC-road.air))/3750;
}
}
