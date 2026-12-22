#include "breakage.hpp"
#include "bay.hpp"
#include "luggage.hpp"
#include "flat150.hpp"
#include "marker_rigid.hpp"
namespace pg::art {
namespace {
using ZN=Zone;
RGB loadTint(double n){
    if(n<5000.)return colorMix(0x314254,0x59d3c8,sqrt(n/5000.));
    if(n<25000.)return colorMix(0x59d3c8,0xffcc53,(n-5000.)/20000.);
    return colorMix(0xffcc53,0xff5233,sat((n-25000.)/35000.));
}
RGB alloy(Stock s){
    switch(s){
    case Stock::Mild:return 0xfbc673;
    case Stock::HSS:return 0xff875c;
    case Stock::UHSS:return 0xea5562;
    case Stock::Toughened:case Stock::Laminate:return 0x8be4c6;
    case Stock::Polymer:case Stock::Polycarbonate:return 0x908dba;
    default:return 0x89cee5;
    }
}
// Beam cross sections are extruded between the same end points used by
// the frame solver. Short gaps reveal broken welds and severed load paths.
void spar(Mesh& m,V a,V b,double r,Paint paint,V up=Z,double h=1.){
    V t=b-a;if(norm2(t)<1.e-9)return;
    V u=unit(cross(t,abs(dot(unit(t),up))>.917?X:up),Y)*r;
    V v=unit(cross(u,t),Z)*(h*r);
    m.face(a-u-v,b-u-v,b+u-v,a+u-v,paint);
    m.face(a+u-v,b+u-v,b+u+v,a+u+v,paint);
    m.face(a+u+v,b+u+v,b-u+v,a-u+v,paint);
    m.face(a-u+v,b-u+v,b-u-v,a-u-v,paint);
}
// A shortened box section closes in alternating lobes. Recover the
// transverse height from the developed length of each plastic half wave.
// The endpoints follow the two actual load-carrying nodes.
void crumple(Mesh& mesh,V a,V b,double r,Paint metal,double rest,double plastic,int index){
    double length=norm(b-a);
    if(length<.0002)return;
    double loss=clamp(min(1.-length/rest,plastic/rest),0.,.99);
    if(loss<.038){spar(mesh,a,b,r,metal,Z,.83);return;}
    V along=(b-a)/length;
    V u=unit(cross(along,abs(along.z)<.88?Z:Y)),v=cross(along,u);
    int halfwaves=2*clamp(int(std::round(rest/(1.93*r))),1,4);
    double h=min(.61*r,.5*rest/halfwaves*sqrt(1.-sq(1.-loss)));
    V prev[8]{};
    for(int k=0;k<=halfwaves*2;k++){
        double t=k/(2.*halfwaves);
        V station=mix(a,b,t);
        double side=(k/2+index)%2==0?1.:-1.;
        double fold=k%2==1?h*side:0.;
        V wide=u*(r+fold*.347),high=v*(r*.83-fold*.307);
        V points[8]={
            station-wide-high,station-high-v*fold,station+wide-high,station+wide-u*fold,
            station+wide+high,station+high+v*fold,station-wide+high,station-wide+u*fold};
        for(int j=0;j<8;j++){
            int n=(j+1)%8;
            if(k){
                auto paint=metal;
                paint.rgb=tint(paint.rgb,(k+j)%4==2?.681:1.);
                mesh.face(prev[j],prev[n],points[n],points[j],paint);
            }
            if(k==0||k==halfwaves*2){
                // Leave the folded front edge of the web visible where
                // tearing exposes the originally hollow rail.
                double f=clamp(1.-.0022/r,.68,.96);
                mesh.face(points[j],points[n],mix(station,points[n],f),mix(station,points[j],f),metal);
            }
        }
        std::copy_n(points,8,prev);
    }
}
void strand(Mesh& m,V a,V b,double r,Paint color){
    V axis=unit(b-a),u=unit(cross(axis,abs(axis.z)>.7?Y:Z)),v=cross(axis,u);
    V normals[]={u,-.5*u+.866*v,-.5*u-.866*v};
    size_t i=m.vertices.size();
    for(auto n:normals){m.vertex(a+n*r,n,color);m.vertex(b+n*r,n,color);}
    for(int k=0;k<3;k++){
        uint32_t l=uint32_t(i+2*k),r=uint32_t(i+2*((k+1)%3));
        m.quad(l,r,r+1,l+1);
    }
}
RGB strain(const Member& link,const ImpactFrame& f,int index){
    auto& a=f.point[link.a];auto& b=f.point[link.b];
    if(f.failure[index]==255)return 0xff4333;
    double draw=abs(f.extension[index]),kink=norm(f.folds[index].get());
    double plastic=max(draw,kink);
    double set=max(norm(a.permanent),norm(b.permanent));
    double v=max({smooth(.0008,.029,set),smooth(.0004,.007,plastic),f.failure[index]/255.});
    V d=V(a.displacement)-b.displacement;
    double force=max(smooth(.0006,.010,norm(d)),(a.contact+b.contact)/255.);
    return colorMix(colorMix(0x72889a,0x72deca,sat(force)),0xff9f40,v);
}
// The two flanges follow different material points. Once a latch or
// hinge has torn away the pin stays on the pillar and the door keeps
// the other half. Don't stretch a connecting line across a failed joint.
void closureBrackets(const FrameDef& def,const PanelView& view,Mesh& m,bool materials){
    auto& f=view.f;
    auto position=[&](int i){return view.pose(i)*(def.patch[i].center+travel(f,i));};
    for(int door=0;door<4;door++){
        V outward=door%2?-Y:Y;
        const auto& supports=def.closures[door];
        auto pickup=[&](int id){
            const auto& b=def.links[id];
            return def.patch[b.a].zone==ZN::DoorEnd?b.a:b.b;
        };
        auto anchor=[&](int id){
            const auto& b=def.links[id];
            return b.a==pickup(id)?b.b:b.a;
        };
        V up=unit(position(anchor(supports[0]))-position(anchor(supports[1])),Z);
        for(int j=0;j<3;j++){
            int id=supports[j],a=pickup(id),b=anchor(id);
            auto& link=def.links[id];
            V from=position(a),to=position(b);
            V span=def.patch[a].center-def.patch[b].center;
            auto& panel=f.parts[door+1];
            bool torn=f.failure[id]==255;
            bool separate=torn||(panel.withdrawn&(1u<<j))||view.stand;
            Paint steel{materials?alloy(Stock::HSS):strain(link,f,id),Diagram};
            Paint plate{tint(steel.rgb,.76),Diagram},pin{torn?0xff7357u:0xd9e6e9u,Diagram};
            // Offset the pivot outboard of the faces of the two channels.
            auto rotation=view.pose(a).r;
            V gap=outward*.037,seat=to+gap,edge=from+rotation*gap;
            V pivot=separate?seat+span*.54:mix(seat,edge,.54);
            V tip=separate?edge-rotation*(span*.46):pivot;
            if(panel.moving){
                auto& pin=panel.pins[j];
                pivot=view.at(b)+pin.anchor;
                tip=view.pose(a)*(panel.center+pin.part);
            }
            m.box(seat,{.033,.019,.081},plate);
            m.box(edge,{.026,.018,.072},steel,rotation);
            for(double z:{-.024,.024})
                m.cylinder(seat+up*z,seat+up*z+outward*.014,.007,pin,6);
            if(j==2){
                // Striker hoop on the post, fork on the returning sheet.
                V leg=up*.015;
                m.line({seat-leg,pivot-leg,pivot+leg,seat+leg},.005,pin,8);
                spar(m,edge,tip,.012,steel,Z,.6);
                V n=unit(tip-edge,X);
                for(int s:{1,-1})spar(m,tip-n*.008+outward*(s*.008),
                    tip+n*.009+outward*(s*.008),.004,steel,Z,1.51);
            }else{
                for(int s:{1,-1}){
                    V u=up*(s*.018);
                    spar(m,seat+u,pivot+u,.013,plate,up,.38);
                    m.cylinder(pivot+u-up*.006,pivot+u+up*.006,.011,steel,10);
                }
                spar(m,edge,tip,.012,steel,up,.91);
                m.cylinder(tip-up*.012,tip+up*.012,.012,steel,10);
                m.cylinder(pivot-up*.029,pivot+up*.029,.006,pin,10);
            }
        }
    }
    // At the front the two hinge pins run across the car. Draw the
    // separate flanges at the nodes that transmit load into the towers
    // and lock support. After failure they keep their own lever arms.
    for(int j=0;j<3;++j){
        int id=def.closures[4][j];
        auto& link=def.links[id];
        bool first=def.patch[link.a].zone==ZN::Hood;
        int a=first?link.a:link.b,b=first?link.b:link.a;
        V upper=view.at(a),base=position(b);
        V span=def.patch[a].at-def.patch[b].center;
        bool torn=f.failure[id]==255;
        Paint iron{materials?alloy(Stock::HSS):strain(link,f,id),Diagram};
        Paint bolt{torn?0xff7357u:0xe9f0e2u,Diagram};
        Paint bed{tint(iron.rgb,.68),Diagram};
        V ledge=torn||view.stand?base+span*.52:mix(base,upper,.52);
        V leaf=torn||view.stand?upper-view.pose(a).r*span*.48:ledge;
        if(j==2){
            m.box(base,{.062,.083,.026},bed);
            for(int s:{1,-1}){
                V dx=X*(s*.012);
                m.cylinder(upper+dx,leaf+dx,.0045,bolt,8);
                spar(m,base+Y*(s*.014),ledge+Y*(s*.014),.012,iron,Y,.66);
            }
            m.cylinder(leaf-X*.012,leaf+X*.012,.0045,bolt,8);
        }else{
            m.box(upper,{.078,.033,.011},bed);
            for(int s:{1,-1}){
                V dy=Y*(s*.018);
                spar(m,base+dy,ledge+dy,.012,bed,Y,.46);
            }
            spar(m,upper,leaf,.012,iron,Y,.70);
            m.cylinder(leaf-Y*.012,leaf+Y*.012,.014,iron,10);
            m.cylinder(ledge-Y*.029,ledge+Y*.029,.006,bolt,10);
        }
    }
}
void lightingHardware(const FrameDef& def,const PanelView& view,Mesh& m){
    auto& f=view.f;
    constexpr Paint socket{0x15191d,Trim},aluminium{0x878987,WheelMetal},clip{0xc1bdac,Matte};
    for(int i=0;i<4;i++){
        const auto& mount=f.mounts[i];
        if(!mount.opened)continue;
        const auto& lens=def.assemblies[i];
        const auto& skin=def.assemblies[i+4];
        const double s=i%2?-1:1,forward=i<2?1:-1;
        V x=X*forward,y=Y*s;
        auto point=[&](int k){return view.at(k);};
        auto lamp=view.pose(lens.pickup[1]);
        // Moulded housings, heat sinks, sockets and locating tabs are
        // already skinned with the optical units. Only torn connections
        // and the free loom need to be drawn across moving carriers.
        V base[3],ledge[3];
        const V front[3]={{3.414,s*.429,.637},{3.378,s*.639,.579},{3.175,s*.717,.708}};
        const V rear[3]={{-.735,s*.465,.93},{-.645,s*.644,.834},{-.663,s*.741,.903}};
        auto onLamp=[&](int j,V v){
            int k=lens.pickup[j];
            return point(k)+lamp.r*(v-def.patch[k].at);
        };
        for(int j=0;j<3;j++){
            base[j]=onLamp(j,i<2?front[j]:rear[j]);
            ledge[j]=point(skin.pickup[j])-view.pose(skin.pickup[j]).r*(x*.034+y*.023);
        }
        for(int j=0;j<3;++j){
            auto& member=def.links[lens.link[j]];
            int id=member.a==lens.pickup[j]?member.b:member.a;
            V at=point(id)-view.pose(id).r*(x*.05+y*.033);
            V end=base[j];
            V arm=unit(end-at,Z);
            bool broken=(mount.mask>>j)&1;
            if(norm(end-at)<.004)continue;
            if(broken){
                V lug=at+arm*min(.032,norm(end-at)*.35);
                spar(m,at,lug,.008,socket,Y,.54);
                m.cylinder(lug-Z*.004,lug+Z*.005,.005,aluminium,7);
                spar(m,end,end-arm*.018,.008,clip,Y,.49);
            }else if(norm(end-at)<.36)spar(m,at,end,.0087,socket,Y,.68);
        }
        // Corrugated loom on the inboard side of the light. The retaining
        // clip and severed end remain on different halves of the joint.
        V pin=onLamp(1,i<2?V{3.228,s*.621,.654}:V{-.649,s*.641,.939});
        V from=base[0]-lamp.r*(x*.042+Z*.037);
        V dest=mount.disconnected?mix(pin,from,.51)-lamp.r.c*.08:pin;
        auto cable=[&](V u,V v,V middle,Paint tint,double r){
            if(norm(v-u)>.51)return;
            V last=u;
            for(int k=1;k<=13;++k){
                double t=k/13.;
                V p=mix(u,v,t)+middle*(4.*t*(1.-t));
                if(norm2(p-last)>1.e-9)m.cylinder(last,p,r*(k%2?1.:.93),tint,6,-1,false);
                last=p;
            }
        };
        cable(from,dest,x*.031-Z*.063,socket,.0054);
        m.box(dest,{.018,.021,.014},clip,lamp.r);
        if(mount.disconnected){
            cable(dest,pin-Z*.039,-y*.023-Z*.031,{0x884431,Rubber},.002);
            cable(dest,pin-Z*.052,y*.019-Z*.027,{0x526571,Rubber},.0015);
        }
        V p=ledge[1],q=ledge[2];
        if(norm(p-q)<.48){
            m.face(p,q,q-Z*.031,p-Z*.018,socket);
            for(int k=0;k<6;k++){
                V u=mix(p,q,(k+.5)/6.);
                m.cylinder(u-Z*.002,u+Z*.004,.004,socket,6);
            }
        }
    }
}
// Draw a cast housing instead of the many intersecting diagonals used to
// solve it. The cross-car and longitudinal axes follow the sampled case.
void driveUnit(const FrameDef& def,const State& car,Mesh& m,int layer,int axle){
    auto& hit=car.shell.impactFrame;
    ZN zone=axle?ZN::RearDrive:ZN::FrontDrive;
    if(hit.shed[def.flanges[axle*2][0]])return;
    V at{},x{},y{};int count=0;
    double work=0,bearing=0;
    for(int i=def.outer;i<int(def.patch.size());i++){
        auto& d=def.patch[i];
        if(d.zone!=zone)continue;
        V p=d.at+pg::travel(hit,i);
        at+=p;y+=p*d.at.y;
        if(d.at.x>(axle?.18:3.))x+=p;
        if(d.at.x<(axle?-.14:2.72))x-=p;
        work+=hit.point[i].work;
        bearing=max(bearing,hit.bearing[i].load());
        count++;
    }
    if(!count)return;
    M axes=ortho(x,y);
    V mid=at/count,up=axes.c,side=axes.b,fore=axes.a;
    RGB tint=layer==4?alloy(Stock::Casting):layer==5?loadTint(bearing):
        colorMix(0x637b8e,0xff9245,smooth(0.,26000.,work));
    double size=layer==5?.84:1.;
    Paint cast=layer>=3?Paint{tint,Diagram}:Paint{0x737678,WheelMetal};
    Paint cap=layer>=3?Paint{colorMix(tint,0x222e3c,.36),Diagram}:Paint{0x34383b,Trim};
    // Both output joints follow the casting, including after isolator
    // failure. Reconstruct the casing and reduction gear around them.
    V diff=.5*(innerJoint(hit,axle*2)+innerJoint(hit,axle*2+1));
    double r=axle?.131:.118;
    V motor=mid-fore*(axle?.109:-.095)+side*.038+up*.022;
    m.cylinder(motor-side*.259,motor+side*.224,r*size,cast,24);
    for(int j=-4;j<=3;j++)m.ring(motor+side*(j*.054),side,(r+.001)*size,.0048,cap,18,4);
    V inverter=mid+up*.129+fore*(axle?.028:-.04);
    m.bevel(inverter,{.27,.421,.089},.013,cap,axes,2);
    for(int j=-3;j<=3;j++)m.box(inverter+up*.045+side*(j*.052),{.241,.008,.009},cast,axes);
    m.cylinder(diff-side*.167,diff+side*.168,.107*size,cast,18);
    for(int i=0;i<3;i++){
        int k=def.isolators[axle][i];
        auto& link=def.links[k];
        int pickup=powerUnit(def.patch[link.a].zone)?link.a:link.b;
        int anchor=pickup==link.a?link.b:link.a;
        V p=def.patch[pickup].at+pg::travel(hit,pickup);
        V q=def.patch[anchor].at+pg::travel(hit,anchor);
        Paint cushion=layer<3?rubber:Paint{hit.failure[k]==255?0xff4433u:colorMix(0x66ccbau,0xffbb60u,hit.failure[k]/255.),Diagram};
        V axis=i==2?side:fore;
        if(hit.failure[k]<255)spar(m,p,q,.02,cast,axis);
        m.cylinder(q-.031*axis,q+.031*axis,.042,cushion,16);
        m.cylinder(q-.037*axis,q+.037*axis,.016,cast,9);
    }
    for(double h:{1.,-1.}){
        int wheel=2*axle+(h<0.);
        V end=diff+h*side*.17,joint=innerJoint(hit,wheel);
        m.cylinder(end,end+side*h*.118,.078*size,cap,14,.054*size);
        m.cylinder(end+side*h*.102,joint,.052*size,cast,16);
        for(int i=0;i<8;i++){
            V bolt=end+fore*(.1*cos(i*pi*.25))+up*(.1*sin(i*pi*.25));
            m.cylinder(bolt-side*h*.006,bolt+side*h*.004,.007,cap,6);
        }
        bool broken=car.wheels[wheel].damage.shaft>=1.||car.wheels[wheel].detached;
        V outer=outerJoint(car,wheel);
        V dir=unit(outer-joint,h*side);
        Paint boot=layer<3?rubber:Paint{broken?0xff4433u:0x263947u,Diagram};
        for(int j=0;j<2;j++){
            if(j&&car.wheels[wheel].detached)continue;
            V point=j?outer:joint;
            V u=j?-dir:dir;
            m.cylinder(point,point+u*.026,.042,cast,16);
            for(int n=0;n<6;n++){
                double rad=.045-n*.0036;
                V from=point+u*(.026+.009*n);
                m.cylinder(from,from+u*.009,rad,boot,12,rad-.009);
            }
        }
        if(!broken)m.cylinder(joint+dir*.074,outer-dir*.074,.014,cast,12);
        else{
            m.cylinder(joint+dir*.074,joint+dir*.157-up*.036,.014,cast,12);
            if(!car.wheels[wheel].detached)m.cylinder(outer-dir*.074,outer-dir*.135-up*.034,.014,cast,12);
        }
        if(layer<3)m.line({motor+h*side*.21,inverter+h*side*.23,inverter+up*.052+h*side*.15},.012,{0xe26628,Rubber},7);
    }
}
void foamStrips(const FrameDef& def,const ImpactFrame& hit,Mesh& m,int layer){
    if(layer==5)return;
    for(size_t j=0;j<def.foam.size();++j){
        const auto& pad=def.foam[j];auto& u=hit.foam[j];
        if(hit.shed[pad.a]||hit.shed[pad.b]||u.strain>=float(Absorber::release))continue;
        if(layer<3&&u.strain<.01f)continue;
        auto& face=def.patch[pad.a];auto& beam=def.patch[pad.b];
        if(layer<3&&face.zone==ZN::Nose)continue;
        V a=pg::travel(hit,pad.a),b=pg::travel(hit,pad.b);
        double strain=clamp((dot(b-a,pad.axis)-pad.clearance)/pad.depth,0.,1.);
        double residual=u.strain-Absorber::recovery(u.strain,Absorber::sample(u.strain));
        double depth=pad.depth*(1.-max(strain,residual));
        if(depth<.003)continue;
        V mid=beam.at+b;
        mid.y=face.at.y+b.y;
        mid.z+=clamp(face.at.z-beam.at.z,-.047,.047);
        mid+=pad.axis*(.02+.5*depth);
        // Stay behind the visible cover when the beam is bending around
        // a pole. The exposed composite face is the weathered inner side.
        double gap=dot(face.at+a-mid,pad.axis)-.5*depth;
        mid-=pad.axis*max(0.,(layer<3?.084:.022)-gap);
        Paint block=layer<3?Paint{0x3e4242,Matte}:Paint{layer==4?0x908dbau:colorMix(0x91a9bc,0xffac43,u.strain),Diagram};
        M basis=ortho(pad.axis,Y);
        m.box(mid,{depth,.074,clamp(pad.area/.073,.012,.069)},block,basis);
        if(layer<3)for(int k=-1;k<=1;k++)
            m.box(mid+pad.axis*(.5*depth)+Y*(k*.018),{.003,.002,.025},{0x2a2c2d,Rubber},basis);
    }
}
}
void structureModel(const State& a,Mesh& mesh,int layer,double bonnet,bool service,int strip,
                    Pose body,const AssemblyView* stand){
    mesh.clear();
    auto& hit=a.shell.impactFrame;
    bool inspect=layer>=3;
    bool materials=layer==4;
    bool bearings=layer==5;
    if(!inspect&&!strip&&bonnet>0)bay::struts(mesh,bonnet);
    if(!inspect&&(stand||hit.moves(Panel::Deck)))luggage::linkage(mesh,{hit,body,stand});
    if(!inspect&&!service&&!hit.hit())return;
    const auto& def=frameDef();
    PanelView view{hit,body,stand};
    size_t vb=inspect?66000:13000;
    mesh.reserve(vb,3*vb);
    auto point=[&](int i){
        auto& j=def.patch[i];
        V d=pg::travel(hit,i);
        if(j.zone==ZN::Hood)d=hoodFold(hit,j.at,d);
        if(!inspect&&(j.zone==ZN::Reinforcement||j.zone==ZN::CrashBox||j.zone==ZN::FrontDrive))d.x-=.056;
        return view.pose(i)*((i<def.outer?j.at:j.center)+d);
    };
    for(int i:{0,1})driveUnit(def,a,mesh,layer,i);
    foamStrips(def,hit,mesh,layer);
    if(inspect&&!bearings)closureBrackets(def,view,mesh,materials);
    for(size_t i=0;i<def.links.size();++i){
        auto& b=def.links[i];bool beam=b.kind==JointType::Beam;
        auto& g=def.patch[b.a];
        bool shell=b.a<def.outer;
        bool failure=hit.failure[i]==255;
        if(!view.connected(b.a,b.b))continue;
        if((powerUnit(g.zone)&&def.patch[b.b].zone==g.zone)||b.kind==JointType::Isolator||
           b.kind==JointType::Hinge||b.kind==JointType::Latch)continue;
        if(bearings&&!beam&&!shell)continue;
        if(bearings&&shell)continue;
        if(!inspect&&(shell||!beam))continue;
        if(!inspect&&(g.zone==ZN::Reinforcement||g.zone==ZN::LowerBeam||g.zone==ZN::UpperRail))continue;
        if(!inspect&&(g.zone==ZN::RearBeam||g.zone==ZN::EndPanel))continue;
        if(!inspect&&g.zone==ZN::Tower&&g.at.x>2.)continue; // Stamped apron in bay.cpp
        if(inspect&&!failure){
            if(b.kind==JointType::Diagonal||b.kind==JointType::Mount)continue;
            if(b.kind==JointType::Spot&&(def.patch[b.b].zone==g.zone||b.length>.145))continue;
        }
        if(!inspect&&(g.zone==ZN::DoorBar||g.zone==ZN::APost||g.zone==ZN::BPost||g.zone==ZN::CPost||
            g.zone==ZN::Bow||g.zone==ZN::RoofRail||g.zone==ZN::Sill||g.zone==ZN::DashBar||
            g.zone==ZN::LockCarrier||g.zone==ZN::Cooling||
            g.zone==ZN::DoorEnd||g.zone==ZN::BeltRail||g.zone==ZN::DoorInner||g.zone==ZN::InnerSill||
            g.zone==ZN::RockerLip||g.zone==ZN::LowerRocker))continue;
        V ap=point(b.a),bp=point(b.b);
        RGB tint=materials?alloy(section(g.zone).stock):strain(b,hit,int(i));
        if(shell&&!failure)tint=colorMix(tint,0x1a232e,materials?.35:.51);
        if(bearings)tint=shell?0x3c4956:loadTint((hit.bearing[b.a].load()+hit.bearing[b.b].load())*.5);
        Paint color=inspect?Paint{tint,Diagram}:Paint{g.zone==ZN::Enclosure?0x292d2fu:0x44484au,WheelMetal};
        double thick=beam?g.radius*(inspect?.647:.523):shell?(failure?.004:.00157):.004;
        if(beam&&g.zone==ZN::DoorInner)thick=.008;
        if(bearings)thick=beam?g.radius*.376:.0016;
        auto segment=[&](V u,V v){
            if(beam)spar(mesh,u,v,thick,color,Z,.83);
            else strand(mesh,u,v,thick,color);
        };
        bool rail=g.zone==ZN::CrashBox||g.zone==ZN::FrontRail||g.zone==ZN::RearRail||
                  g.zone==ZN::Reinforcement||g.zone==ZN::RearBeam||g.zone==ZN::UpperRail||g.zone==ZN::Sill||
                  g.zone==ZN::LowerRocker||g.zone==ZN::RockerLip||g.zone==ZN::InnerSill||
                  g.zone==ZN::LowerBeam||g.zone==ZN::LowerBox||g.zone==ZN::EndPanel;
        if(beam&&!failure&&rail)crumple(mesh,ap,bp,thick,color,b.length,-hit.extension[i],int(i));
        else if(!failure)segment(ap,bp);
        else {
            auto d=unit(bp-ap)*min(norm(bp-ap)*.33,.44*b.length);
            segment(ap,ap+d);segment(bp-d,bp);
        }
    }
    if(!inspect&&strip<3)lightingHardware(def,view,mesh);
    if(inspect){
        for(int i=0;i<int(def.patch.size());i++){
            if(!hit.visible(i))continue;
            if(bearings){
                auto b=hit.bearing[i];
                if(!b.peak)continue;
                double size=.009+.022*sqrt(sat(b.load()/60000.));
                Paint paint{loadTint(b.load()),Diagram};
                mesh.ellipsoid(point(i),{size,size,size},paint,{},10,6);
                // This is the partner at peak load. Broken attachments
                // can move apart subsequently, so don't imply a new beam.
                if(!view.connected(i,b.other)||(hit.bearing[b.other].other==i&&b.other<i))continue;
                V from=point(i),to=point(b.other);
                double len=norm(to-from);
                if(len<.01)continue;
                int n=clamp(int(ceil(len/.034)),1,14);
                for(int j=0;j<n;j++)
                    strand(mesh,mix(from,to,j*1./n),mix(from,to,(j+.62)/n),size*.224,paint);
                continue;
            }
            auto& m=hit.point[i];
            if(!(m.contact||m.pressure>0||m.tear>0))continue;
            double size=m.contact?.014:.0069;
            RGB tint=m.contact?0xfff0a3:m.tear?0xff4333:0xff9e4c;
            if(materials)tint=alloy(section(def.patch[i].zone).stock);
            mesh.box(point(i),{size,size,size},{tint,Diagram});
        }
    }
}
namespace {
void mobileFixture(Mesh& m,const Trolley& t){
    m.reserve(33000,61000);
    m.pose={t.center,rz(t.yaw)};
    constexpr Paint frame{0xe9571e,Matte},flank{0x2a333b,WheelMetal},bolt{0xcbd1d4,Chrome},
        sheet{0x727c83,WheelMetal},paint{0xfbfbf0,Matte},mark{0x12161a,Matte},steel{0x939fa1,WheelMetal};
    // Rigid sled. Axle positions, tread, and back plate are measured
    // from the same CG as the moving impact face.
    for(int s:{-1,1}){
        m.box({-.44,s*.536,-.035},{3.74,.117,.23},frame);
        m.box({-.44,s*.536,.094},{3.74,.132,.029},flank);
        m.box({-.44,s*.536,-.164},{3.74,.132,.029},flank);
        for(double x:{t.crab()?1.118:1.,t.crab()?-1.4728:-2.}){
            M crab=rz(t.crab()?-27.*deg:0.);
            V hub{x,s*(t.crab()?.9398:.75),-.215},axis=crab.b*s;
            m.cylinder(hub,hub-Y*s*(t.crab()?.42:.264),.078,flank,12);
            m.box(hub-axis*.195+Z*.018,{.2,.087,.211},steel);
            m.profile(hub,axis,{{-.094,.169},{-.099,.225},{-.078,.276},{-.059,.285},
                {.059,.285},{.078,.276},{.099,.225},{.094,.171}},rubber,32);
            m.cylinder(hub-axis*.088,hub+axis*.088,.175,sheet,28);
            m.cylinder(hub+axis*.086,hub+axis*.091,.136,flank,24);
            m.cylinder(hub+axis*.089,hub+axis*.128,.063,frame,18);
            for(int j=0;j<6;++j){
                V stud=hub+axis*.092+crab*ry(pi*j/3.)*X*.097;
                m.cylinder(stud,stud+axis*.014,.0105,bolt,6);
            }
        }
        spar(m,{-1.36,-s*.44,.027},{.754,s*.44,.027},.038,flank);
        spar(m,{.487,s*.483,.059},{1.437,s*.483,.315},.037,frame);
        for(int i=0;i<30;++i){
            m.box({-1.397+.06*i,.599*s,-.035},{.060,.004,.064},i%2?paint:mark);
        }
    }
    for(double x:{-2.245,-1.469,.354,1.306})m.box({x,0,-.045},{.136,1.22,.187},frame);
    for(int j=0;j<7;++j)m.box({-.023,0,.118+j*.028},{.674,.92,.025},j%2?sheet:steel);
    for(int s:{-1,1})m.box({-.023,.289*s,.229},{.695,.071,.193},flank);
    m.box({1.457,0,-.01},{.086,1.712,.8},frame);
    m.box({1.405,0,.36},{.098,1.716,.076},flank);
    for(int j=0;j<24;++j){
        V y=Y*((j-11.5)*.071);
        m.box(V{1.406,0,.4}+y,{.095,.071,.006},j%2?paint:mark);
        for(double x:{-.065,.064}){
            V p=V{1.45+x,0,.34}+y;
            m.cylinder(p-X*.016,p+X*.009,.009,j%2?bolt:flank,6);
        }
    }
    // A continuous set of crush strips, with coloured bands at the
    // layer interfaces. Each strip shortens by its actual compression.
    for(int i=0;i<t.size();++i){
        double crush=t.cells[i].compression,depth=max(.004,t.depth()-t.recess(i)-crush);
        double y=t.transverse()+t.pitchU(i),z=t.pitchZ(i)-.5;
        auto strip=[&](double back,double front,Paint tint,double w=0.){
            front=min(front,depth);
            if(front<=back+.0001)return;
            m.box({1.5+(front+back)*.5,y,z},{front-back,t.stepU()-w,t.stepZ()-w},tint);
        };
        if(t.side()){
            RGB color=(abs(y)<.25?0xacb9bc:0x9ba6ac);
            if(z>.05)color=tint(color,.885);
            strip(0,depth,{color,WheelMetal},.0008);
            strip(depth-.004,depth+.003,t.recess(i)==0?flank:paint,.0016);
        }else{
            strip(0,.09,sheet,.0005);
            strip(.09,.54,steel,.0008);
            strip(.54,depth,{0xc7cdce,WheelMetal},.0008);
            strip(depth-.004,depth+.003,((i%16)/4+(i/16)/4)%2?paint:Paint{0xd7dedd},.0016);
        }
        if(crush>.018){
            // Frayed sheet edges become visible where adjacent strips part.
            V q{1.501+depth,y,z};
            V dy=Y*(t.stepU()*.475),dz=Z*(t.stepZ()*.46);
            double buckle=clamp(.19*crush,0.,.011);
            V vertex=q+X*buckle+dy*(sin(36.*i)*.37);
            m.triangle(q-dy-dz,q+dy-dz,vertex,steel);
            m.triangle(q+dy+dz,q-dy+dz,vertex,steel);
        }
    }
    m.pose={};
}
}
void roundedBarrier(Mesh& m,const Object& o){
    using F=Flat150;
    constexpr Paint coat{0x3e4a51,WheelMetal},plate{0x78838a,WheelMetal},bolt{0xc3c8c5,WheelMetal},
        iron{0x22292c,Trim},paper{0xe6e5dc,Matte},orange{0xff671d,Matte};
    int hand=o.edge();
    V origin=o.center.flat(),up=Z*F::height;
    M r=rz(o.yaw);
    auto corner=[&](int i){return origin+r*F::contour(i%F::points,hand);};
    for(int i=0;i<F::points;++i){
        V a=corner(i),b=corner(i+1);
        if(hand<0)std::swap(a,b);
        bool front=i<=F::segments||i==F::points-1;
        V n=unit(cross(b-a,Z));
        m.face(a,b,b+up,a+up,front?plate:coat,n);
        m.triangle(origin+up,a+up,b+up,iron);
        m.triangle(origin,b,a,coat);
        auto stripe=[&](double z,double h,Paint ink){
            V d=Z*z+n*.0009;
            m.face(a+d,b+d,b+d+Z*h,a+d+Z*h,ink,n);
        };
        if(front){
            stripe(.084,.055,orange);stripe(.15,.009,paper);
            stripe(1.386,.055,orange);stripe(1.454,.009,paper);
            V na=n,nb=n;
            if(i<F::segments){
                V h=origin+r*F::mirror(F::hub-F::origin,hand);
                na=unit(a-h);nb=unit(b-h);
            }
            V z=up+Z*.0008;
            m.face(a+z,b+z,b+z-nb*F::plate,a+z-na*F::plate,bolt,Z);
        }else{
            for(double z:{.021,.239,.53,.82,1.10,1.39,1.493})stripe(z,.017,iron);
        }
    }
    V nose=corner(0),wide=r.b*hand,back=r.a;
    // Contrast scale on the flat face. The two circular fiducials are
    // centred on the physical tangent of the curved nose.
    for(int i=0;i<24;i++){
        V p=nose+Z*(.2+i*.05)-back*.001;
        m.box(p+wide*(i%2?.021:.045),{.002,i%2?.042:.09,.004},paper,r);
    }
    for(int j:{0,1}){
        V p=nose+wide*.187+Z*(.358+j*.848)-back*.001;
        for(int i=0;i<32;++i){
            V d=r.b*cos(i*pi/16.)+Z*sin(i*pi/16.);
            V e=r.b*cos((i+1)*pi/16.)+Z*sin((i+1)*pi/16.);
            m.triangle(p,p+e*.076,p+d*.076,(i/8)%2?iron:paper);
        }
        m.ring(p,-back,.076,.003,paper,40,6);
    }
    for(int i=0;i<14;i++){
        V p=nose+wide*.92+Z*(.1+.102*i)-back*.001;
        m.box(p,{.002,.155,.101},i%2?iron:paper,r);
    }
    for(double x:{.107,.821})for(double y:{.597,.937}){
        V p=nose+back*x+wide*y+up;
        m.cylinder(p,p+Z*.006,.023,coat,16);
        m.cylinder(p+Z*.006,p+Z*.021,.014,bolt,6);
    }
}
void testFixture(Mesh& m,int id,const State& state,const Road& road){
    m.clear();
    auto& cart=state.trolley;
    if(id==-3){
        V center=state.body.p;
        V o{std::floor(center.x),std::floor(center.y),0.};
        // World-fixed survey lattice over the same relief as the tyres.
        auto point=[&](int i,int j){
            V p=o+V{i/12.,j/12.,0.};
            p.z=state.soil.height(road,p);
            return p;
        };
        for(int i=-84;i<84;i++)for(int j=-72;j<72;j++){
            V a=point(i,j),b=point(i+1,j),c=point(i+1,j+1),d=point(i,j+1);
            m.face(a,b,c,d,Paint{0x444c52u,SurveyFloor});
        }
        return;
    }
    if(id==Trolley::id&&cart.enabled()){mobileFixture(m,cart);return;}
    if(MarkerLoads::fixture(id)){
        int k=MarkerLoads::slot(id);
        if(auto* def=markerDef(road,k);def&&def->movableTest())
            apronProp(m,*def,state.markers.pose(*def,k),state.driven.face(k));
        return;
    }
    auto& objects=site().objects;
    if(id<0||id>=int(objects.size()))return;
    auto& b=objects[id];
    if(b.bundle>=0){stackMesh(m,b,state.bundles.stacks[b.bundle]);return;}
    if(b.edge()){roundedBarrier(m,b);return;}
    V at=b.center;
    constexpr Paint dark{0x32383e,Trim},steel{0x939fa1,WheelMetal},paper{0xe7e6dc,Matte},orange{0xff641b,Matte};
    if(b.round()){
        double r=b.half.x;
        V base=at-Z*b.half.z;
        V top=base+Z*(b.half.z*2.);
        m.cylinder(base,top,r,dark,48);
        m.cylinder(base,base+Z*.019,r+.032,steel,48);
        for(int i=0;i<8;i++){
            V foot=base+heading(i*pi/4)*(r+.018);
            m.cylinder(foot,foot+Z*.025,.0097,dark,6);
        }
        for(int i=0;i<8;i++){
            double h=.043+i*.25;
            m.cylinder(base+Z*h,base+Z*(h+.006),r+.0003,steel,48,-1,false);
        }
        for(double h:{.091,1.646}){
            m.cylinder(base+Z*h,base+Z*(h+.073),r+.0007,orange,48,-1,false);
            m.cylinder(base+Z*(h+.085),base+Z*(h+.097),r+.001,paper,48,-1,false);
        }
        for(int k=0;k<12;k++){
            double p=k*pi/6;
            for(int j=0;j<28;j++){
                double z=.25+.05*j;
                V q=base+Z*z;
                V a=heading(p)*(r+.001);
                V c=heading(p+(j%5?.092:.19))*(r+.001);
                m.face(q+a,q+c,q+c+Z*.003,q+a+Z*.003,paper);
            }
        }
        return;
    }
    // Clip the visual length of large walls outside the work area. The
    // contact plane and tested overlap are unchanged.
    M r=rz(b.yaw);
    V half=b.half;
    if(b.kind==Solid::Foam){
        double d=state.shell.barrierCrush;
        at+=r.a*(d*.5);half.x-=d*.5;
        m.box(at,half*2.,{0x597784,Trackside},r);
        for(int i=-5;i<=5;i++)
            m.box(at-r.a*(half.x+.007)+r.b*(i*.58),{.019,.348,1.21},i%2?paper:dark,r);
        return;
    }
    if(id==0)half.y=1.816;
    if(id==1){at-=Y*(half.y-1.742);half.y=1.742;}
    m.box(at,half*2.,dark,r);
    for(int i=-1;i<=1;i+=2){
        V end=at+r.b*(i*half.y);
        m.box(end,{2*half.x,.014,2*half.z},steel,r);
        for(int j=0;j<8;j++){
            V q=end+r.b*(i*.014)+Z*((j-3.5)*.24*half.z);
            m.box(q,{2*half.x,.016,.232*half.z},j%2?dark:orange,r);
        }
    }
    for(int i=-1;i<=1;i+=2){
        V end=at+r.a*(i*half.x);
        m.box(end,{.002,half.y*2.,half.z*2},steel,r);
        for(int j=0;j<16;j++){
            V p=end+r.a*(i*.002)+r.b*((j-7.5)*half.y*.125);
            m.box(p,{.003,.119*half.y,half.z*2.},j%2?Paint{0x5d6772,Trim}:Paint{0x717c82,Trim},r);
            for(double z:{-1.,1.})m.box(p+Z*(z*(half.z-.095))+r.a*(i*.004),{.004,.126*half.y,.12},(j+int(z>0))%2?dark:paper,r);
        }
    }
}
}
