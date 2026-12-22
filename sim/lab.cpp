#include "lab.hpp"
#include "dimensions.hpp"
#include "marker_rigid.hpp"
#include <algorithm>
#include <fstream>
#include <iomanip>
namespace pg {
std::vector<ImpactClip::PanelEvent> ImpactClip::events(Panel id)const{
    std::vector<PanelEvent> list;
    if(frames.empty()||id==Panel::Shell||int(id)<0||int(id)>=panelCount)return list;
    const auto& p=frames.back().shell.impactFrame.parts[int(id)];
    auto add=[&](double time,const char* name){
        if(!(time>frames.front().clock+1.e-7))return;
        int k=clamp(int(std::ceil((time-frames.front().clock)/spec::tick-1.e-7)),0,end());
        list.push_back({k,name,(time-zero)*1000.});
    };
    add(p.checkBreak,isDoor(id)?"Check strap torn":"Travel stop torn");
    for(int j=0;j<mountsOn(id);j++){
        constexpr const char* door[]={"Upper hinge torn","Lower hinge torn","Latch torn"};
        constexpr const char* hinges[]={"Left hinge torn","Right hinge torn","Latch torn"};
        add(p.pins[j].torn,isDoor(id)?door[j]:hinged(id)?hinges[j]:"Mount torn");
    }
    if(!p.withdrawn)add(p.moving,"Panel moving");
    add(p.free,"Detached");
    add(p.onGround,"Ground contact");
    add(p.settled,"At rest");
    std::stable_sort(list.begin(),list.end(),[](auto& a,auto& b){return a.ms<b.ms;});
    return list;
}

bool ImpactClip::preset(Launch test,Setup setup,SolveProgress* progress){
    Car c;
    // The approach lasts the same amount of time at any launch speed.
    test.position(c,setup);
    spec=c.spec;fromDrive=false;
    frames.clear();
    int ticks=test.panels()?1000:250;
    frames.reserve(ticks+1);
    frames.push_back(c.state);
    for(int i=1;i<=ticks;i++){
        if(progress&&!progress->update(i-1,ticks))return false;
        c.step(Launch::neutral);
        frames.push_back(c.state);
    }
    analyse(.084);
    return true;
}
bool ImpactClip::captured(const Recording& run,const State& impact,SolveProgress* progress,double onset){
    auto& hit=impact.shell.impactFrame;
    double time=onset<0?hit.episodeTime:onset;
    int firstTick=int(std::floor((time-run.initial().clock)/spec::tick));
    int start=clamp(firstTick-42,0,run.size());
    int last=clamp(firstTick+(hit.moving?958:208),start,run.size());
    Car c;
    // Returning from a replay, a tow or a drive resumed from a saved state
    // can leave the actual collision outside the recorder's retained window.
    if(firstTick<0||last<=start||firstTick>run.size()){
        int t=clamp(int(std::llround((impact.clock-run.initial().clock)/spec::tick)),0,run.size());
        start=last=t;
    }
    run.seek(c,start);spec=c.spec;fromDrive=true;
    frames.clear();frames.reserve(last-start+1);
    frames.push_back(c.state);
    for(int t=start;t<last;t++){
        if(progress&&!progress->update(t-start,last-start))return false;
        run.play(c,t);
        frames.push_back(c.state);
    }
    analyse(time);
    return true;
}
void ImpactClip::analyse(double expected){
    trace.clear();trace.reserve(frames.size());
    peakForce=peakOffset=peakStructure=first=last=0;
    zero=expected;object=point=-1;
    kmh=3.6*norm(frames.front().v);angle=0.;at={1.43,0,.7};normal={};
    const auto& base=frames.front().shell.impactFrame;
    auto& def=frameDef();
    // Use the onset, not the last scrape and not the largest permanent set.
    for(const State& a:frames){
        auto& f=a.shell.impactFrame;
        if(!f.hit()||(fromDrive&&f.episodeTime<expected-.001))continue;
        zero=f.episodeTime;kmh=3.6*f.episodeSpeed;angle=f.episodeAngle;
        at=f.episodeAt;normal=f.episodeNormal;object=f.episodeObject;point=f.episodeNode;
        break;
    }
    first=clamp(int(std::llround((zero-frames.front().clock)/spec::tick)),0,int(frames.size())-1);
    last=first;
    double impulse=frames.front().shell.impulse;
    for(const State& a:frames){
        auto& f=a.shell.impactFrame;
        ImpactReading m{};
        m.ms=(a.clock-zero)*1000;m.speed=norm(a.v)*3.6;
        // Bin every substep impulse into its enclosing two-millisecond
        // sample, so narrow impulses survive plotting and CSV export.
        // Include direct obstacle loads on the wheels, including a wheel
        // caught in the barrier after release. An internal bearing reaction
        // between a wheel and the body must not enter this trace again.
        m.load=max(0.,a.shell.impulse-impulse)/spec::tick;
        impulse=a.shell.impulse;
        m.work=f.work+f.ruptureWork-base.work-base.ruptureWork;
        m.deltaV=norm(a.v-frames[first].v);
        m.touched=f.touched;m.broken=f.broken;
        if(f.hit()){
            for(int i=0;i<int(def.patch.size());i++){
                if(!f.visible(i)){
                    m.shed+=i<def.outer&&f.shed[i]==1;
                    continue;
                }
                double d=norm2(contactTravel(f,i)-contactTravel(base,i));
                if(i>=def.outer){
                    if(d>m.internal){m.member=i;m.internal=d;}
                    m.innerSet=max(m.innerSet,norm2(plasticSet(f,i)-plasticSet(base,i)));
                    continue;
                }
                if(d>m.travel){m.point=i;m.travel=d;}
                m.permanent=max(m.permanent,norm2(plasticSet(f,i)-plasticSet(base,i)));
            }
            m.travel=sqrt(m.travel);m.permanent=sqrt(m.permanent);
            m.internal=sqrt(m.internal);m.innerSet=sqrt(m.innerSet);
            for(size_t j=0;j<def.foam.size();++j){
                m.stored+=f.foam[j].elastic;
                m.padSet+=double(f.foam[j].crushed)-base.foam[j].crushed;
                m.viscous+=double(f.foam[j].viscous)-base.foam[j].viscous;
            }
            for(auto& u:f.mountsEV)m.dislodged+=u.released>0;
            for(auto& v:f.joints)m.shafts+=v.failed>0;
            if(frames.size()==1){
                auto data=survey(a.shell);
                m.point=data.node;m.travel=data.peak;m.permanent=data.permanent;m.work=data.energy;
                for(int j=def.outer;j<int(def.patch.size());j++)if(!f.shed[j]){
                    double d=norm(pg::travel(f,j));
                    if(d>m.internal){m.member=j;m.internal=d;}
                    m.innerSet=max(m.innerSet,norm(plasticSet(f,j)));
                }
            }
        }
        trace.push_back(m);
        if(m.load>trace[peakForce].load)peakForce=end();
        if(m.travel>trace[peakOffset].travel)peakOffset=end();
        if(m.internal>trace[peakStructure].internal)peakStructure=end();
        if(m.load>6000)last=end();
    }
    signals.read(*this);
    intrusion.read(*this);
}
Gauge ImpactClip::gauge(int id,int k)const{
    const auto& d=frameDef();
    if(id<0||id>=int(d.patch.size())||k<0||k>end())return {};
    const auto& now=frames[k].shell.impactFrame;
    const auto& first=frames.front().shell.impactFrame;
    const Form& p=now.point[id];
    const Form base=end()>0?first.point[id]:Form{};
    Gauge g;
    g.shift=contactTravel(now,id)-(end()>0?contactTravel(first,id):V{});
    g.set=plasticSet(now,id)-(end()>0?plasticSet(first,id):V{});
    g.travel=norm(g.shift);
    g.work=max(0.,double(p.work)-base.work);
    g.impulse=max(0.,double(p.impulse)-base.impulse);
    g.bearingImpulse=max(0.,double(now.bearing[id].impulse)-(end()>0?first.bearing[id].impulse:0.));
    if(k>0)g.bearingLoad=max(0.,double(now.bearing[id].impulse)-frames[k-1].shell.impactFrame.bearing[id].impulse)/spec::tick;
    if(k>0)g.load=max(0.,double(p.impulse)-frames[k-1].shell.impactFrame.point[id].impulse)/spec::tick;
    for(int j:d.adjacency[id]){
        // Gauge the elastic axial component in the current chord. A failed
        // joint can close again and carry compression, but never tension.
        bool broken=now.failure[j]==255;
        g.lost+=broken&&(end()==0||first.failure[j]!=255);
        auto& b=d.links[j];
        if(now.shed[b.a]||now.shed[b.b])continue;
        if(discrete(b.kind)){
            V e=V(now.point[b.b].displacement)-V(now.point[b.a].displacement)-now.folds[j].get();
            double load=abs(dot(e,b.axis))*b.k*(1.-now.failure[j]/255.);
            if(load>g.linkLoad){g.link=j;g.linkLoad=load;}
            continue;
        }
        V chord=d.patch[b.b].center-d.patch[b.a].center+
                V(now.point[b.b].displacement)-now.point[b.a].displacement;
        double ext=norm(chord)-b.length-now.extension[j];
        if(broken&&ext>0.)continue;
        double load=abs(ext*b.k);
        if(load>g.linkLoad){g.link=j;g.linkLoad=load;}
    }
    return g;
}
GaugeTrace ImpactClip::probe(int id,int joint)const{
    GaugeTrace t;
    if(id<0||id>=int(frameDef().patch.size())||frames.empty()||
       frames.front().shell.impactFrame.shed[id]==ImpactFrame::absent)return t;
    const auto& d=frameDef();
    if(joint>=0){
        if(joint>=int(d.links.size()))return {};
        auto& m=d.links[joint];
        if(!discrete(m.kind)||(m.a!=id&&m.b!=id))return {};
        t.joint=joint;
    }
    t.id=id;t.samples.reserve(frames.size());
    for(int k=0;k<=end();++k){
        auto g=gauge(id,k);
        if(t.joint>=0){
            // A joint gauge follows the two ends of the connection.
            // Unlike the patch gauge, this measures the full elastic
            // resultant including shear. Viscous drag is excluded.
            const auto& f=frames[k].shell.impactFrame;
            const auto& m=d.links[joint];
            double direction=id==m.a?-1.:1.;
            g.shift=(V(f.point[m.b].displacement)-V(f.point[m.a].displacement))*direction;
            g.set=f.folds[joint].get()*direction;
            g.travel=norm(g.shift);
            g.link=joint;
            g.linkLoad=m.k*norm(g.shift-g.set)*(1.-f.failure[joint]/255.);
            if(f.moving)for(int owner=1;owner<panelCount;owner++){
                const auto& p=f.parts[owner];if(!p.moving)continue;
                auto& part=d.parts[owner];
                for(int s=0;s<mountsOn(Panel(owner));s++){
                    auto& socket=part.sockets[s];
                    if(socket.link!=joint)continue;
                    auto& pin=p.pins[s];Pose base=frame(k);
                    V tip=p.pose*pin.part;
                    V anchor=worldPatch(f,socket.support,base);
                    int peer=f.shed[socket.support]==ImpactFrame::independent?int(d.part[socket.support]):0;
                    anchor+=(peer?f.parts[peer].pose.r:base.r)*pin.anchor;
                    g.shift=base.r.inv(tip-anchor)*(id==socket.pickup?1.:-1.);
                    g.travel=norm(g.shift);
                    g.linkLoad=pin.force;
                }
            }
            if(f.failure[joint]==255&&t.release<0)t.release=k;
            if(g.linkLoad>=10.&&t.loaded<0)t.loaded=k;
        }
        t.samples.push_back(g);
        if(g.impulse>0&&t.firstContact<0&&end()>0)t.firstContact=k;
        if(g.bearingImpulse>0&&t.firstBearing<0&&end()>0)t.firstBearing=k;
        if(g.bearingLoad>t.samples[t.peakBearing].bearingLoad)t.peakBearing=k;
        if(g.travel>t.samples[t.peakOffset].travel)t.peakOffset=k;
    }
    for(int k=1;k<=end();++k)if(t.force(k)>t.force(t.peakForce))t.peakForce=k;
    return t;
}
bool ImpactClip::exportData(const fs::path& path,int id,int joint)const{
    if(frames.empty()||path.empty())return false;
    auto& def=frameDef();
    auto pick=probe(id,joint);
    std::error_code fail;
    fs::path points=path.parent_path()/(path.stem().string()+"-patches.csv");
    fs::path mounts=path.parent_path()/(path.stem().string()+"-mounts.csv");
    fs::path pads=path.parent_path()/(path.stem().string()+"-absorbers.csv");
    fs::path tmp=path.string()+".tmp",patchTemp=points.string()+".tmp",mountTemp=mounts.string()+".tmp";
    fs::path padTemp=pads.string()+".tmp";
    std::ofstream out(tmp),patch(patchTemp),fasteners(mountTemp),absorbers(padTemp);
    if(!out||!patch||!fasteners||!absorbers)return false;
    out<<std::setprecision(10)<<"relative_ms,speed_kmh,mean_2ms_force_N,outer_peak_displacement_m,outer_peak_permanent_m,plastic_and_fracture_J,deltaV_ms,touched,failed_links,zone,at_x,at_y,at_z,offset_x,offset_y,offset_z,contact_patches,driver_curtain,passenger_curtain,driver_bag,passenger_bag,peak_patch,total_impulse_Ns,normal_work_J,shear_work_J,damping_J,tyre_work_J,cart_speed_ms,cart_work_J,cart_set_m,cart_yaw_rad,car_x,car_y,car_z,car_yaw_rad,car_wx,car_wy,car_wz";
    out<<",self_contact_Ns,self_sliding_J,inner_patch,inner_zone,inner_motion_m,inner_permanent_m,shed_skin_count,foam_stored_J,foam_crush_J,foam_rate_J,drive_mounts_lost,shafts_lost";
    out<<",fixture_fx_N,fixture_fy_N,fixture_fz_N,shell_ground_fx_N,shell_ground_fy_N,shell_ground_fz_N";
    out<<",driver_seat_bag,passenger_seat_bag,far_side_bag,front_bags_ms,curtains_ms,seat_bags_ms";
    out<<",panel_normal_N,external_wheel_normal_N,panel_impulse_Ns";
    out<<",panel_motion_mask,remaining_sprung_mass_kg,transferred_panel_energy_J";
    out<<",platform_speed_ms,platform_distance_m,platform_work_J,mobile_fixture_Ns,mount_and_body_Ns";
    out<<",core_fibre_strain,core_racking,core_bow_mm,core_blocked_fraction,fan_jammed,leak_patch,opening_mm2,leak_ml_s,coolant_fraction,coolant_deg_C,cooling_W,leaked_heat_J";
    for(int j=spec.load.rearDriveOnly()?2:0;j<4;j++)out<<','<<wheelName(j)<<"_joint_excursion_mm,"<<wheelName(j)<<"_shaft_failed";
    const int loose=MarkerLoads::fixture(object)?MarkerLoads::slot(object):-1;
    auto* deflect=markerDef(spec.road,loose);
    double targetWork=0.,targetImpulse=0.,wheelImpulse=0.,wheelWork=0.;
    double priorWork=0.,priorImpulse=0.,priorWheel=0.,priorRim=0.;
    if(deflect)out<<",target_slot,target_kg,target_speed_ms,target_spin_rad_s,target_squeeze_mm,target_impulse_Ns,target_work_J,target_wheel_impulse_Ns,target_wheel_work_J";
    if(pick){
        out<<",probe_id,probe_zone";
        out<<(joint>=0?",joint_dx,joint_dy,joint_dz,joint_travel_m,joint_set_m":",probe_dx,probe_dy,probe_dz,probe_motion_m,probe_permanent_m");
        out<<",probe_plastic_J,probe_impulse_Ns,probe_mean_2ms_N,probe_lost_links,loaded_member";
        out<<(joint>=0?",joint_elastic_resultant_N":",member_elastic_axial_N");
        out<<",bearing_mean_2ms_N,bearing_impulse_Ns";
    }
    out<<'\n';
    const auto& initial=frames.front().shell.impactFrame;
    for(int i=0;i<=end();i++){
        auto& m=trace[i];const auto& a=frames[i];const auto& f=a.shell.impactFrame;
        out<<m.ms<<','<<m.speed<<','<<m.load<<','<<m.travel<<','<<m.permanent<<','<<m.work<<','<<m.deltaV<<','<<m.touched<<','<<m.broken;
        V p{},d{};
        std::string_view zone;
        if(m.point>=0){
            auto& g=def.patch[m.point];
            p=g.at;d=gauge(m.point,i).shift;zone=section(g.zone).name;
        }
        int count=0;for(auto& b:f.point)count+=b.contact!=0;
        out<<','<<zone<<','<<p.x<<','<<p.y<<','<<p.z<<','<<d.x<<','<<d.y<<','<<d.z<<','<<count;
        for(int flag:{LeftCurtain,RightCurtain,DriverBag,PassengerBag})out<<','<<!!(f.airbags&flag);
        out<<','<<m.point<<','<<a.shell.impulse-frames.front().shell.impulse<<','<<f.normalWork-initial.normalWork<<','<<f.shearWork-initial.shearWork
           <<','<<f.loss-initial.loss<<','<<f.tyreWork-initial.tyreWork
           <<','<<norm(a.trolley.v)<<','<<a.trolley.work<<','<<a.trolley.maxSet<<','<<a.trolley.yaw
           <<','<<a.body.p.x<<','<<a.body.p.y<<','<<a.body.p.z<<','<<pg::angle(a.body.r.a)<<','<<a.w.x<<','<<a.w.y<<','<<a.w.z;
        out<<','<<f.internalImpulse-initial.internalImpulse<<','<<f.internalSlip-initial.internalSlip;
        out<<','<<m.member<<','<<(m.member<0?"":section(def.patch[m.member].zone).name)<<','<<m.internal
           <<','<<m.innerSet<<','<<m.shed<<','<<m.stored<<','<<m.padSet<<','<<m.viscous<<','<<m.dislodged<<','<<m.shafts;
        auto& before=frames[max(0,i-1)].shell;
        for(V delta:{a.shell.fixtureImpulse()-before.fixtureImpulse(),a.shell.groundImpulse-before.groundImpulse})
            out<<','<<delta.x/spec::tick<<','<<delta.y/spec::tick<<','<<delta.z/spec::tick;
        for(int flag:{LeftSeat,RightSeat,MiddleBag})out<<','<<!!(f.airbags&flag);
        for(double time:{f.frontAt,f.curtainsAt,f.seatsAt}){
            out<<',';
            if(time>0.)out<<(time-zero)*1000.;
        }
        double panel=(f.impulse-before.impactFrame.impulse)/spec::tick;
        out<<','<<panel<<','<<max(0.,m.load-panel)<<','<<f.impulse-initial.impulse;
        out<<','<<f.moving<<','<<carriedMass(spec.load,f).kg<<','<<f.carriedEnergy-initial.carriedEnergy;
        auto platform=Platform::at(spec,a);
        out<<','<<norm(platform.velocity)<<','<<norm(platform.travel)<<','<<a.roadWork
           <<','<<a.shell.transfer.outside<<','<<a.shell.transfer.received;
        auto& core=a.shell.cooler;
        out<<','<<core.strain<<','<<core.rack<<','<<core.bow*1000<<','<<core.blockage<<','<<core.jammed
           <<','<<(core.origin<0?-1:def.cooling+core.origin)<<','<<core.hole*1.e6<<','<<core.flow*1.e6
           <<','<<core.fill<<','<<a.ev.coolant<<','<<a.ev.cooling<<','<<core.lostHeat;
        for(int j=spec.load.rearDriveOnly()?2:0;j<4;j++)out<<','<<1000.*f.joints[j].plunge<<','<<(f.joints[j].failed>0.);
        if(deflect){
            auto& target=a.markers.bodies[loose];
            bool found=false;
            double d=0.;
            for(int j=0;j<a.driven.count;++j)if(a.driven.ids[j]==loose){
                auto& face=a.driven.faces[j];
                found=true;
                d=face.depth;targetWork=priorWork+face.work;targetImpulse=priorImpulse+face.impulse;
                wheelImpulse=priorRim+face.rimImpulse;wheelWork=priorWheel+face.rimWork;
            }
            if(!found){
                priorWork=targetWork;priorImpulse=targetImpulse;
                priorRim=wheelImpulse;priorWheel=wheelWork;
            }
            out<<','<<loose<<','<<deflect->mass()*spec.road.massFactor(*deflect)
               <<','<<norm(target.velocity.value())<<','<<norm(target.spin.value())
               <<','<<d*1000.<<','<<targetImpulse<<','<<targetWork<<','<<wheelImpulse<<','<<wheelWork;
        }
        if(pick){
            const auto& v=pick.samples[i];
            out<<','<<id<<','<<section(def.patch[id].zone).name<<','<<v.shift.x<<','<<v.shift.y<<','<<v.shift.z
               <<','<<v.travel<<','<<norm(v.set)<<','<<v.work<<','<<v.impulse<<','<<v.load<<','<<v.lost<<','<<v.link<<','<<v.linkLoad
               <<','<<v.bearingLoad<<','<<v.bearingImpulse;
        }
        out<<'\n';
    }
    patch<<std::setprecision(10)<<"id,zone,skin,estimated_material,gauge_mm,yield_MPa,young_GPa,rest_x_m,rest_y_m,rest_z_m,dx_m,dy_m,dz_m,set_x_m,set_y_m,set_z_m,max_motion_m,ms_at_max_motion,force_peak_2ms_N,first_contact_bin_end_ms,plastic_J,impulse_Ns,failed_links,links,sliding_J,lifetime_peak_tool,streak_degrees,pole_axis_mm,shed,bearing_Ns,bearing_peak_2ms_N,lifetime_peak_pair_N,opposing_patch,opposing_zone"
           <<",pole_stroke_mm,normal_x,normal_y,normal_z,pole_direction_x,pole_direction_y,pole_direction_z\n";
    for(int i=0;i<int(def.patch.size());++i){
        if(initial.shed[i]==ImpactFrame::absent)continue;
        auto t=probe(i);auto& g=t.samples.back();
        const auto& p=def.patch[i];const auto& s=section(p.zone);
        patch<<i<<','<<s.name<<','<<(i<def.outer)<<','<<s.metal().name<<','<<s.gauge<<','<<s.metal().yield<<','<<s.metal().young
             <<','<<p.at.x<<','<<p.at.y<<','<<p.at.z<<','<<g.shift.x<<','<<g.shift.y<<','<<g.shift.z<<','<<g.set.x<<','<<g.set.y<<','<<g.set.z
             <<','<<t.samples[t.peakOffset].travel<<','<<trace[t.peakOffset].ms<<','<<t.samples[t.peakForce].load<<',';
        if(t.firstContact>=0)patch<<trace[t.firstContact].ms;
        const auto& mark=frames.back().shell.impactFrame.point[i];
        constexpr const char* surfaces[]={"","pole","barrier","ground","foam","honeycomb","loose object"};
        static_assert(std::size(surfaces)==int(Counterface::Loose)+1);
        patch<<','<<g.work<<','<<g.impulse<<','<<g.lost<<','<<def.adjacency[i].size()
             <<','<<mark.rubbing-initial.point[i].rubbing<<','<<surfaces[int(mark.tool)]<<',';
        if(mark.tool!=Counterface::None)patch<<mark.streak*180./256.;
        patch<<',';
        if(mark.tool==Counterface::Pole)patch<<mark.poleMM;
        patch<<','<<int(frames.back().shell.impactFrame.shed[i]);
        const auto& second=frames.back().shell.impactFrame.bearing[i];
        patch<<','<<g.bearingImpulse<<','<<t.samples[t.peakBearing].bearingLoad<<','<<second.load()<<',';
        if(second.peak)patch<<second.other<<','<<section(def.patch[second.other].zone).name;
        else patch<<',';
        auto& stamps=frames.back().shell.impactFrame.impressions;
        if(i<def.outer&&stamps[i].stroke){
            auto& m=stamps[i];V n=m.normal(),a=m.axis();
            patch<<','<<m.stroke*.1<<','<<n.x<<','<<n.y<<','<<n.z<<','<<a.x<<','<<a.y<<','<<a.z;
        }else patch<<",,,,,,,";
        patch<<'\n';
    }
    // Break and circuit times come from the contact substeps. Preserve
    // pre-existing breaks for a second impact, even before the clip.
    fasteners<<std::setprecision(10)<<"assembly,side,lug,member,pickup,anchor,estimated_pullout_mm,estimated_yield_N,lifetime_peak_elastic_N,lifetime_peak_motion_mm,initial_damage,final_damage,release_ms,circuit_open_ms,final_angle_deg\n";
    const auto& finalFrame=frames.back().shell.impactFrame;
    {
        fs::path file=path.parent_path()/(path.stem().string()+"-panels.csv");
        fs::path temp=file.string()+".tmp";
        std::ofstream pieces(temp);
        pieces<<std::setprecision(10)
            <<"relative_ms,assembly,id,estimated_mass_kg,state,held_mask,withdrawn_mask,torn_mask,check_strap_J,check_failed_ms,"
              "moving_ms,free_ms,ground_ms,rest_ms,angle_deg,world_x_m,world_y_m,world_z_m,world_vx_ms,world_vy_ms,world_vz_ms,"
              "world_wx_rad_s,world_wy_rad_s,world_wz_rad_s,secondary_normal_Ns,secondary_plastic_J,secondary_sliding_J,release_energy_J";
        for(int i=1;i<=mountSlots;i++)
            pieces<<",mount_"<<i<<"_peak_N,mount_"<<i<<"_peak_travel_mm,mount_"<<i<<"_torn_ms";
        pieces<<'\n';
        auto event=[&](double t){pieces<<',';if(t>0.)pieces<<(t-zero)*1000.;};
        auto vector=[&](V v){pieces<<','<<v.x<<','<<v.y<<','<<v.z;};
        for(int k=0;k<=end();++k){
            auto& a=frames[k];auto& f=a.shell.impactFrame;
            auto base=frame(k);
            for(int i=1;i<panelCount;i++){
                auto id=Panel(i);auto& p=f.parts[i];
                pieces<<trace[k].ms<<','<<panelName(id)<<','<<i<<','<<panelMass(id)<<','<<p.phase()
                    <<','<<p.holding(id)<<','<<p.withdrawn<<','<<p.failed<<','<<p.checkWork;
                for(double t:{p.checkBreak,p.moving,p.free,p.onGround,p.settled})event(t);
                pieces<<','<<p.angle/deg;
                if(p.moving){
                    vector(p.pose.p);vector(p.v);vector(p.spin());
                }else{
                    V position{},velocity{};double mass=0.;
                    for(int j:def.parts[i].nodes)if(f.visible(j)){
                        double dm=def.patch[j].mass;
                        position+=worldPatch(f,j,base)*dm;
                        velocity+=V(f.point[j].velocity)*dm;
                        mass+=dm;
                    }
                    if(mass>0.){
                        V centre=position/mass;vector(centre);
                        vector(a.v+cross(a.body.r*a.w,centre-a.body.p)+a.body.r*(velocity/mass));
                        vector(a.body.r*a.w);
                    }else pieces<<",,,,,,,,,";
                }
                pieces<<','<<p.impulse<<','<<p.work<<','<<p.sliding<<','<<p.energy;
                for(int j=0;j<mountSlots;j++){
                    if(j>=mountsOn(id)){pieces<<",,,";continue;}
                    auto& pin=p.pins[j];
                    pieces<<','<<pin.peak<<','<<1000.*pin.slip;event(pin.torn);
                }
                pieces<<'\n';
            }
        }
        pieces.close();if(!pieces)return false;
        fs::rename(temp,file,fail);if(fail)return false;
    }
    for(int i=0;i<mountCount;i++){
        constexpr const char* names[]={"headlamp","rear lamp","front fascia","rear fascia"};
        auto& m=finalFrame.mounts[i];auto& fixture=def.assemblies[i];
        for(int j=0;j<3;j++){
            int link=fixture.link[j],p=fixture.pickup[j];
            auto& member=def.links[link];
            int anchor=p==member.a?member.b:member.a;
            fasteners<<names[i/2]<<','<<(i%2?"right":"left")<<','<<(j+1)<<','<<link<<','<<p<<','<<anchor<<','
                     <<1000.*member.breakPoint<<','<<member.tension*spec.yield<<','<<m.peakElastic[j]<<','<<1000.*m.peakSlip[j]
                     <<','<<initial.failure[link]/255.<<','<<finalFrame.failure[link]/255.<<',';
            if(m.mask&(1u<<j))fasteners<<1000.*(m.brokenAt[j]-zero);
            fasteners<<',';
            if(m.disconnected)fasteners<<1000.*(m.disconnected-zero);
            fasteners<<','<<m.angle/deg<<'\n';
        }
    }
    for(int door=0;door<int(def.closures.size());door++){
        for(int j=0;j<3;j++){
            int link=def.closures[door][j];auto& u=def.links[link];
            const auto& mount=finalFrame.closures[door*3+j];
            int pickup=def.patch[u.a].zone==Zone::DoorEnd||def.patch[u.a].zone==Zone::Hood?u.a:u.b;
            if(door==4)fasteners<<(j==2?"hood latch,centre":j?"hood hinge,right":"hood hinge,left");
            else fasteners<<(door<2?"front door ":"rear door ")<<(j==0?"upper hinge":j==1?"lower hinge":"latch")
                         <<','<<(door%2?"right":"left");
            fasteners<<','<<j+1<<','<<link<<','<<pickup<<','<<(pickup==u.a?u.b:u.a)<<','
                     <<1000.*u.breakPoint<<','<<u.tension*spec.yield<<','<<mount.peak<<','<<1000.*mount.reach
                     <<','<<initial.failure[link]/255.<<','<<finalFrame.failure[link]/255.<<',';
            if(mount.released)fasteners<<1000.*(mount.released-zero);
            fasteners<<",,\n";
        }
    }
    for(int i=spec.load.rearDriveOnly()?1:0;i<2;++i){
        for(int j=0;j<3;j++){
            int link=def.isolators[i][j];auto& u=def.links[link];
            const auto& mount=finalFrame.mountsEV[i*3+j];
            int pickup=powerUnit(def.patch[u.a].zone)?u.a:u.b;
            fasteners<<(i?"rear drive":"front drive")<<','<<(j==0?"left":j==1?"right":i?"rear":"front")
                     <<','<<j+1<<','<<link<<','<<pickup<<','<<(pickup==u.a?u.b:u.a)<<','<<1000.*u.breakPoint
                     <<','<<u.tension*spec.yield<<','<<mount.peak<<','<<1000.*mount.reach
                     <<','<<initial.failure[link]/255.<<','<<finalFrame.failure[link]/255.<<',';
            if(mount.released)fasteners<<1000.*(mount.released-zero);
            fasteners<<",,\n";
        }
    }
    absorbers<<std::setprecision(10)<<"id,bumper,cover_patch,beam_patch,area_m2,depth_mm,clearance_mm,initial_peak_strain,final_peak_strain,expelled,first_expulsion_bin_ms,peak_stored_J,final_stored_J,crush_J,rate_loss_J\n";
    for(size_t j=0;j<def.foam.size();++j){
        auto& pad=def.foam[j];auto& start=initial.foam[j];auto& u=finalFrame.foam[j];
        absorbers<<j<<','<<(pad.axis.x>0?"front":"rear")<<','<<pad.a<<','<<pad.b<<','<<pad.area<<','
                 <<1000.*pad.depth<<','<<1000.*pad.clearance<<','<<start.strain<<','<<u.strain
                 <<','<<(u.strain>=float(Absorber::release))<<',';
        int first=-1;float peak=0.;
        for(int k=0;k<=end();++k){
            const auto& f=frames[k].shell.impactFrame.foam[j];
            peak=max(peak,f.elastic);
            if(k>0&&first<0&&f.strain>=float(Absorber::release))first=k;
        }
        if(first>=0&&start.strain<float(Absorber::release))absorbers<<trace[first].ms;
        absorbers<<','<<peak<<','<<u.elastic<<','<<(u.crushed-start.crushed)<<','<<(u.viscous-start.viscous)<<'\n';
    }
    out.close();patch.close();fasteners.close();absorbers.close();
    if(!out||!patch||!fasteners||!absorbers)return false;
    {
        fs::path file=path.parent_path()/(path.stem().string()+"-wheels.csv");
        fs::path tmp=file.string()+".tmp";
        std::ofstream tires(tmp);
        tires<<std::setprecision(10)
            <<"relative_ms,corner,free,hub_x_m,hub_y_m,hub_z_m,world_vx_ms,world_vy_ms,world_vz_ms,"
              "spin_rads,phase_rad,axle_x,axle_y,axle_z,dent_mm,dent_u,dent_v,dent_w,estimated_dent_work_J,"
              "fixture_N,fixture_Ns,wheel_to_shell_N,wheel_to_shell_Ns,contact_x_m,contact_y_m,contact_z_m,"
              "outer_N,arch_N,opening_N,floor_N,other_N,wheel_dK_from_shell_J,estimated_interface_loss_J,"
              "world_dpx_from_shell_Ns,world_dpy_from_shell_Ns,world_dpz_from_shell_Ns\n";
        for(int k=0;k<=end();++k)for(int j=0;j<4;++j){
            const auto& a=frames[k];auto& r=a.body.r;
            auto mass=carriedMass(spec.load,a.shell.impactFrame);
            auto& w=a.wheels[j];auto& t=w.transfer;
            auto& before=frames[max(0,k-1)].wheels[j].transfer;
            auto& start=frames.front().wheels[j].transfer;
            V hub,velocity,axis;
            if(w.detached){
                hub=mass.center+r.inv(w.freePos-a.body.p);
                velocity=w.freeVel;axis=r.inv(w.freeAxis);
            }else{
                auto g=geometry(w,j,a.rack.travel);
                hub=g.point;axis=(rz(w.angle)*rx(-side(j)*w.camber)).b;
                velocity=a.v+r*(cross(a.w,hub-mass.center)+g.tangent*w.dq+w.damage.complianceV);
            }
            auto xyz=[&](V v){tires<<','<<v.x<<','<<v.y<<','<<v.z;};
            tires<<trace[k].ms<<','<<wheelName(j)<<','<<w.detached;
            xyz(hub);xyz(velocity);
            tires<<','<<w.omega<<','<<w.phase;
            xyz(axis);tires<<','<<1000.*w.form.stroke;xyz(w.form.axis);
            double J=t.impulse-before.impulse;
            tires<<','<<w.form.work-frames.front().wheels[j].form.work
                <<','<<(t.external-before.external)/spec::tick<<','<<t.external-start.external
                <<','<<J/spec::tick<<','<<t.impulse-start.impulse;
            if(J>1.e-7)xyz((t.firstMoment-before.firstMoment)/J);else tires<<",,,";
            for(int i=0;i<5;++i)tires<<','<<(t.zones[i]-before.zones[i])/spec::tick;
            tires<<','<<t.work-start.work<<','<<t.loss-start.loss;
            xyz(t.vector-start.vector);tires<<'\n';
        }
        tires.close();if(!tires)return false;
        fs::rename(tmp,file,fail);if(fail)return false;
    }
    {
        fs::path file=path.parent_path()/(path.stem().string()+"-hood.csv");
        fs::path temp=file.string()+".tmp";
        std::ofstream ribs(temp);
        if(!ribs)return false;
        ribs<<std::setprecision(10)<<"relative_ms,strip,y_mm,shortening_mm,fold_rise_mm,fold_velocity_ms,hinge_set_mm,hinge_work_J,contact_vertical_N,end_thrust_N\n";
        for(int k=0;k<=end();++k)for(int j=0;j<17;++j){
            const auto& rib=frames[k].shell.impactFrame.hood[j];
            ribs<<trace[k].ms<<','<<j+1<<','<<87*(j-8)<<','<<1000.*rib.shortening<<','
                <<1000.*rib.rise<<','<<rib.speed<<','<<1000.*rib.set<<','<<rib.work-initial.hood[j].work
                <<','<<rib.contact<<','<<rib.thrust<<'\n';
        }
        ribs.close();if(!ribs)return false;
        fs::rename(temp,file,fail);if(fail)return false;
    }
    {
        fs::path file=path.parent_path()/(path.stem().string()+"-dimensions.csv");
        fs::path temp=file.string()+".tmp";
        std::ofstream dims(temp);
        dims<<std::setprecision(10)<<"relative_ms,view,from,to,nominal_mm,fit_mm,start_mm,span_mm,change_mm,ax_mm,ay_mm,az_mm,bx_mm,by_mm,bz_mm,broken_a,broken_b\n";
        const auto& g=bodyGrid();
        std::vector<V> coords(g.marks.size());
        std::vector<double> base(g.spans.size());
        for(int i=0;i<=end();i++){
            const auto& f=frames[i].shell.impactFrame;
            for(size_t j=0;j<coords.size();j++)coords[j]=g.marks[j].position(f)*1000.;
            for(int j=0;j<int(g.spans.size());j++){
                const auto& s=g.spans[j];
                const auto& a=g.marks[s.a];const auto& b=g.marks[s.b];
                V from=coords[s.a],to=coords[s.b];double length=norm(to-from);
                if(i==0)base[j]=length;
                dims<<trace[i].ms<<','<<viewLabel(s.view)<<','<<a.id<<','<<b.id<<','<<s.nominal<<','<<g.length(j)
                    <<','<<base[j]<<','<<length<<','<<length-base[j]<<','<<from.x<<','<<from.y<<','<<from.z
                    <<','<<to.x<<','<<to.y<<','<<to.z<<','<<(f.failure[a.member]==255)<<','<<(f.failure[b.member]==255)<<'\n';
            }
        }
        dims.close();if(!dims)return false;
        fs::rename(temp,file,fail);if(fail)return false;
    }
    if(intrusion){
        fs::path file=path.parent_path()/(path.stem().string()+"-footwell.csv");
        fs::path temp=file.string()+".tmp";
        std::ofstream cabin(temp);
        using Room=Compartment;
        auto& pattern=Room::sideOf(intrusion.hand);
        cabin<<std::setprecision(10)<<"relative_ms,side,group,marker,pre_x_mm,pre_y_mm,pre_z_mm,rearward_mm,inward_mm,up_mm,point_mm,group_mm,broken,alignment_rms_mm,reference_intact,wheel_load_N,fold_mm,fold_set_mm,fold_work_J,group_end_mm";
        if(intrusion.reference)cabin<<(intrusion.hand<0?",CEP2501_post_mm,VTP2510_post_mm":",VTN2510_post_mm");
        cabin<<'\n';
        for(int k=0;k<=end();++k){
            auto& report=intrusion.history[k];
            auto& fold=frames[k].shell.impactFrame.web[intrusion.hand<0];
            for(int j=0;j<Room::count;++j){
                auto g=Room::group(j);
                V xyz=pattern.mark[j].position(initial)*1000.,d=report.delta[j];
                cabin<<trace[k].ms<<','<<(intrusion.hand<0?"right":"left")<<','<<Room::names[g]<<','<<pattern.mark[j].id
                    <<','<<xyz.x<<','<<xyz.y<<','<<xyz.z<<','<<d.x<<','<<d.y<<','<<d.z<<','<<report.measured[j]
                    <<','<<report.movement[g]<<','<<report.disconnected[j]<<','<<report.error<<','<<report.valid
                    <<','<<intrusion.force[k]<<','<<fold.x*1000.<<','<<fold.set*1000.<<','<<fold.work
                    <<','<<intrusion.history.back().movement[g];
                if(intrusion.reference){
                    if(intrusion.hand<0)cabin<<','<<rightTest[0].mm[g]<<','<<rightTest[1].mm[g];
                    else {cabin<<',';if(leftTest[0].mm[g]>=0.)cabin<<leftTest[0].mm[g];}
                }
                cabin<<'\n';
            }
        }
        cabin.close();if(!cabin)return false;
        fs::rename(temp,file,fail);if(fail)return false;
    }
    if(signals.pole){
        const auto& pole=signals.pole;
        fs::path file=path.parent_path()/(path.stem().string()+"-pole.csv");
        fs::path temp=file.string()+".tmp";
        std::ofstream pins(temp);
        pins<<std::setprecision(10)<<"bin_center_ms,support,height_m,axis_x,axis_y,nhtsa_channel,model_mean_kN,recorded_mean_kN,model_gauss3ms_kN,recorded_gauss3ms_kN,model_Ns_to_center,recorded_Ns_to_center\n";
        for(int i=0;i<Pulse::bins;i++){
            auto integral=pole.sample(Pulse::ms(i),true);
            for(int j=0;j<PoleGrid::cells;j++){
                pins<<Pulse::ms(i)<<','<<j+1<<','<<PoleGrid::z[j]<<','<<pole.axis.x<<','<<pole.axis.y<<',';
                if(pole.measured)pins<<35+j;
                auto output=[&](const PoleSlice& v){
                    pins<<','<<v.model[j]<<',';
                    if(pole.measured)pins<<v.record[j];
                };
                output(pole.raw[i]);output(pole.filtered[i]);output(integral);pins<<'\n';
            }
        }
        pins.close();if(!pins)return false;
        fs::rename(temp,file,fail);if(fail)return false;
        file=path.parent_path()/(path.stem().string()+"-print.csv");
        temp=file.string()+".tmp";
        std::ofstream print(temp);
        print<<std::setprecision(10)<<"height_m,world_azimuth_deg,cell_area_mm2,first_ms,peak_ms,peak_normal_kN,normal_Ns_0_200ms\n";
        auto& accumulated=pole.impulse[Pulse::end];
        for(int j=0;j<PoleGrid::size;j++){
            int touch=-1,peak=-1;
            for(int i=Pulse::begin;i<Pulse::end;i++){
                if(pole.raw[i].print[j]>0.f&&touch<0)touch=i;
                if(peak<0||pole.filtered[i].print[j]>pole.filtered[peak].print[j])peak=i;
            }
            print<<PoleGrid::height*(j/PoleGrid::columns+.5)<<','<<PoleGrid::azimuth(j%PoleGrid::columns)/deg
                 <<','<<1.e6*PoleGrid::arc*PoleGrid::height<<',';
            if(touch>=0)print<<Pulse::ms(touch)<<','<<Pulse::ms(peak)<<','<<pole.filtered[peak].print[j];
            else print<<",,0";
            print<<','<<accumulated.print[j]<<'\n';
        }
        print.close();if(!print)return false;
        fs::rename(temp,file,fail);if(fail)return false;
    }
    if(signals){
        int number=Launch::measured(signals.study).number();
        fs::path data=path.parent_path()/(path.stem().string()+"-"+std::to_string(number)+".csv");
        fs::path tmpData=data.string()+".tmp";
        std::ofstream csv(tmpData);
        csv<<std::setprecision(10)<<"nhtsa_test,bin_center_ms";
        const char* channel[]={
            signals.study==Study::Wall?"rear_sills_minus_X_g":"cg_right_Y_g",
            signals.study==Study::Pole?"pole_FY_kN":signals.study==Study::Wall?"wall_FX_163of176_kN":"cart_AX_times_mass_kN",
            signals.study==Study::Wall?"rear_sills_down_Z_g":"cg_minus_X_g"};
        for(int j=0;j<signals.count;j++)for(auto mode:{"mean2ms","gauss3ms"})for(bool ref:{false,true}){
            std::string name;
            if(auto tap=signals.station(j))name="channel_"+std::to_string(tap->number)+"_g";
            else name=signals.study==Study::Wall&&j==1&&!ref?"wall_FX_all_kN":channel[j];
            csv<<','<<(ref?"reference":"model")<<'_'<<name<<'_'<<mode;
        }
        csv<<'\n';
        for(int i=0;i<Pulse::bins;i++){
            csv<<number<<','<<Pulse::ms(i);
            for(int j=0;j<signals.count;j++)for(bool smooth:{false,true})for(auto p:{&signals.model,&signals.record})
                csv<<','<<(smooth?p->filtered:p->binsRaw)[i][j];
            csv<<'\n';
        }
        csv.close();
        if(!csv)return false;
        if(signals.wall){
            fs::path file=path.parent_path()/(data.stem().string()+"-grid.csv");
            fs::path temp=file.string()+".tmp";
            std::ofstream grid(temp);
            grid<<std::setprecision(10)<<"bin_center_ms,cell,channel,assumed_lateral_m,assumed_height_m,available,model_mean_kN,recorded_mean_kN,model_gauss3ms_kN,recorded_gauss3ms_kN,model_Ns_to_center,recorded_Ns_to_center\n";
            for(int i=0;i<Pulse::bins;i++){
                auto& w=signals.wall;
                auto& a=w.raw[i];auto& b=w.filtered[i];
                auto integral=w.sample(Pulse::ms(i),true);
                for(int j=0;j<WallGrid::size;++j){
                    bool available=w.usable(j);
                    grid<<Pulse::ms(i)<<','<<WallGrid::name(j)<<'-'<<std::setfill('0')<<std::setw(2)<<WallGrid::number(j)
                        <<std::setfill(' ')<<','<<107+j<<','<<WallGrid::y(j%WallGrid::cols)<<','<<WallGrid::z(j/WallGrid::cols)<<','<<available;
                    auto output=[&](const WallPair& v){
                        grid<<','<<v.model.cell[j]<<',';
                        if(available)grid<<v.record.cell[j];
                    };
                    output(a);output(b);output(integral);grid<<'\n';
                }
            }
            grid.close();if(!grid)return false;
            fs::rename(temp,file,fail);if(fail)return false;
        }
        fs::rename(tmpData,data,fail);if(fail)return false;
    }
    fs::rename(padTemp,pads,fail);if(fail)return false;
    fs::rename(mountTemp,mounts,fail);if(fail)return false;
    fs::rename(patchTemp,points,fail);if(fail)return false;
    fs::rename(tmp,path,fail);return !fail;
}
void ImpactLab::preview(Launch task,const Setup& cfg,const Car* drive){
    launch=task;
    if(drive)view=*drive;else task.position(view,cfg,0.);
    clip.spec=view.spec;clip.fromDrive=drive!=nullptr;
    clip.frames.clear();clip.frames.push_back(view.state);
    clip.analyse(drive?view.state.shell.impactFrame.episodeTime:0.);
    if(!drive){
        clip.object=task.fixture();
        clip.at=view.frame().local(task.target())+Z*.487;
        if(task.small())clip.at+=Y*(task.hand()*(spec::width*.25+.15));
        clip.angle=task.side()?75.*deg:task.kind==ImpactCase::Rear?pi:0.;
    }
    playing=false;index=0;fraction=0;
}
bool ImpactLab::prepare(Launch test,const Setup& cfg,SolveProgress* progress){
    launch=test;
    if(!clip.preset(launch,cfg,progress))return false;
    seek(0);playing=true;
    return true;
}
bool ImpactLab::capture(const Recording& run,const State& a,SolveProgress* progress,double onset){
    launch={};
    if(!clip.captured(run,a,progress,onset))return false;
    seek(end());playing=false;
    return true;
}
void ImpactLab::seek(int i){
    index=clamp(i,0,end());
    view.spec=clip.spec;view.sprung=carriedMass(clip.spec.load,clip.frames[index].shell.impactFrame);
    view.state=clip.frames[index];view.massMask=view.state.shell.impactFrame.moving;fraction=0;
    if(index>=end())playing=false;
}
void ImpactLab::advance(double elapsed){
    if(!playing)return;
    const double t=fraction+elapsed*rate/pg::spec::tick;
    int n=int(t+1.e-9);
    if(n)seek(index+n);
    fraction=t-n;
}
void ImpactLab::play(){
    if(index>=end())seek(0);
    playing=!playing&&index<end();
}
}
