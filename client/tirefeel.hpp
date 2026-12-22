#pragma once
#include "model.hpp"

namespace pg::touch {
// The force curve falls again after peak grip. Force by itself cannot
// distinguish a tire on the way in from a tire that is already sliding.
// Read the solved contact, including pneumatic trail, on the physics clock.
struct TireFeel {
    // Both plots and the mixer use the same scale. In particular,
    // the transition from a loaded tire to a sliding one must not
    // appear as a loss of intensity when the aligning torque falls.
    static double intensity(double edge,double scrub,double spin){
        return .32*edge+.97*scrub+.81*spin;
    }
    double intensity()const{return intensity(edge,slide,spin);}
    double contact=0.,speed=0.,utilization=0.,demand=0.;
    double edge=0.,slide=0.,spin=0.,cadence=0.;
    bool locked=false;
    // On a rapid turn the next slow approach beat can come *after*
    // the tire has slid. Give the first beat extra definition while the
    // lateral force is rising. The input is the loaded patch, so steering
    // on a jack or pointing the stick at full lock cannot fire a pulse.
    double approach(const Corner& w,int i,double& held,double dt)const{
        if(dt<=0.||contact<.38)held=edge;
        else held=relax(held,edge,36.,dt);
        if(edge-held<=.018||edge<=.018)return edge;
        double lateral=w.fy/max(1.,w.grip);
        double share=abs(w.sideSpeed)/max(.08,speed);
        double rise=smooth(.018,.075,edge-held)*smooth(.018,.106,edge)
                   *smooth(.55,.92,share)*smooth(.41,.70,abs(lateral));
        // The lateral reaction already has a direction while the body
        // is still rolling onto the outside tires. Retain the load split.
        double outside=smooth(-.41,.63,-side(i)*lateral);
        double load=clamp(w.load/5350.,.16,1.14);
        return edge+rise*max(0.,(.13+.455*outside)*load-edge);
    }
    explicit TireFeel(const Corner& w){
        if(w.detached||w.load<80.||w.grip<=1.)return;
        contact=smooth(80.,1600.,w.load);
        // omega advances after contact. Use the longitudinal slip saved
        // alongside the forces, including the solver's walking-speed floor.
        double vx=abs(w.surfaceSpeed);
        double forward=abs(w.slip)*max(1.25,vx),lateral=abs(w.sideSpeed);
        speed=std::hypot(forward,lateral);
        utilization=sat(std::hypot(w.fx,w.fy)/w.grip);
        if(speed<.08||w.slipPower<5.)return;
        // A wheel may straddle a material boundary. Average slip at the
        // peak by available force in each of the three tread bands.
        double peak=0.,support=0.;
        for(auto& patch:w.tire.band){
            double force=patch.load*patch.mu;
            peak+=force*material(patch.surface).peakSlip*rubber::peakScale(w.compound,patch.surface,patch.depth);
            support+=force;
        }
        peak=support>1.?peak/support:material(w.material).peakSlip;
        double longitudinal=abs(w.slip)/peak;
        double across=lateral/(max(1.25,vx)*(.82*peak+.039));
        demand=std::hypot(longitudinal,across);
        // Invert the trail falloff in tireContact where there is enough
        // lateral force to measure it. This includes combined braking
        // and steering, and lets the casing take up load before the cue.
        double trail=abs(w.fy)*w.trail;
        if(trail>1.){
            double used=sqrt(max(0.,(trail/max(.2,abs(w.align))-1.)/1.62));
            double trust=smooth(.16,.56,abs(w.fy)/w.grip)*smooth(1.,4.,vx);
            demand=mix(demand,clamp(used,.36*demand,1.52*demand),.78*trust);
        }
        double rolling=contact*smooth(.08,.52,speed)*smooth(5.,125.,w.slipPower);
        double load=clamp(w.load/5350.,.12,1.24);
        double turn=lateral/speed,along=forward/speed;
        double lateralShare=turn*turn;
        // Supported outside wheels carry most of a steering cue. Keep a
        // spinning inside tire audible even after substantial load transfer.
        double weight=mix(.63+.37*load,.19+.81*load,lateralShare);
        double ready=smooth(.64,.99,utilization)*smooth(.26,.65,demand);
        double away=smooth(.74,1.36,demand);
        double strain=sat((demand-.93)/2.6);
        bool braking=w.slip*w.surfaceSpeed<0.&&vx>.75;
        locked=braking&&abs(w.slip)>.84;
        double skid=smooth(.13,.96,speed);
        double loss=sqrt(sat(w.slipPower/22500.));
        // Ordinary longitudinal flex under acceleration or ABS is
        // different from a spinning or dragging tread. Let the pedal
        // carry the valve action while the contact still rolls.
        // A wheel pulling at nearly the full longitudinal limit can
        // still be rolling. Warn just before it breaks away, provided
        // it is transmitting real force. At normal dry launch loads the
        // tread mostly flexes, and a brake release belongs to the pedal.
        double pulling=braking?0.:smooth(.55,.79,longitudinal)*smooth(.81,.95,utilization)
                                    *smooth(.40,1.30,forward);
        edge=rolling*weight*ready*mix(.095+.60*pulling,1.,lateralShare)*(1.-.94*away);
        slide=rolling*weight*turn*away*skid*(.41+.36*strain+.23*loss);
        spin=rolling*weight*along*away*skid*(.40+.25*loss+.35*speed/(speed+10.));
        if(braking)spin*=smooth(1.,2.,longitudinal);
        // Cadence is in physical time. Changing the player's strength
        // slider must not move either the threshold or the repetition rate.
        double breakaway=away*skid;
        cadence=5.+4.8*ready+breakaway*(3.8+5.*strain+8.*speed/(speed+12.));
        if(locked)cadence*=.82;
    }
};

// A contact readout is independent of the selected haptic gains. In a
// combined maneuver report the stronger loss. A braked tire rotating too
// slowly is distinct from a driven tire spinning faster than the road.
struct TireReadout {
    enum Phase:uint8_t { Airborne, Rolling, Loading, Front, Rear, Both, Spin, Drag, Locked };
    double speed=0.,edge=0.,across[2]{},along=0.;
    bool braking=false,locked=false,loaded=false;
    void add(const Corner& w,int i,const TireFeel& contact){
        if(!contact.contact)return;
        speed=max(speed,contact.speed);
        if(contact.contact<.38)return;
        loaded=true;
        edge=max(edge,contact.edge);
        if(contact.demand<1.)return;
        across[i/2]=max(across[i/2],contact.slide);
        if(contact.spin>along){
            along=contact.spin;
            braking=w.slip*w.surfaceSpeed<0.&&abs(w.surfaceSpeed)>.75;
        }
        locked|=contact.locked&&contact.spin>.22;
    }
    Phase phase()const{
        if(!loaded)return Airborne;
        if(locked)return Locked;
        double lateral=max(across[0],across[1]);
        if(along>.15&&along>lateral)return braking?Drag:Spin;
        if(lateral>.15){
            if(across[1]<max(.15,.55*lateral))return Front;
            if(across[0]<max(.15,.55*lateral))return Rear;
            return Both;
        }
        return max({edge,lateral,along})>.106?Loading:Rolling;
    }
    static const char* name(Phase state){
        switch(state){
            case Airborne:return "No contact";
            case Rolling:return "Rolling";
            case Loading:return "Near limit";
            case Front:return "Front sliding";
            case Rear:return "Rear sliding";
            case Both:return "Sliding";
            case Spin:return "Wheelspin";
            case Drag:return "Brake slip";
            case Locked:return "Lockup";
        }
    }
};
} // namespace pg::touch
