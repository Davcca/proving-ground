#pragma once
#include "math.hpp"

namespace pg {
// Private test fittings for this car. Disabling an inverter leaves the
// actual motor, reduction gear and shafts in the car. A clutch bridges
// the two half-shafts of one axle. There is no center differential.
enum class Motors:uint8_t { Both,Rear,Front,Count };
enum class Clutches:uint8_t { Open,Both,Rear,Front,Count };
struct DriveKit {
    // The last byte of Load used to be required to be zero. Keep the
    // stock setup identical and reject any unused high bits on input.
    uint8_t bits=0;
    constexpr Motors motors()const{return Motors(bits&3);}
    constexpr Clutches clutches()const{return Clutches(bits>>2);}
    constexpr void set(Motors m){bits=(bits&~3u)|unsigned(m);}
    constexpr void set(Clutches d){bits=(bits&3u)|(unsigned(d)<<2);}
    constexpr bool valid()const{return motors()<Motors::Count&&clutches()<Clutches::Count;}
    constexpr bool powered(int axle)const{return motors()!=(axle?Motors::Front:Motors::Rear);}
    constexpr bool fitted(int axle)const{
        auto d=clutches();
        return d==Clutches::Both||d==(axle?Clutches::Rear:Clutches::Front);
    }
    static constexpr auto name(Motors m){
        return m==Motors::Both?"Both motors":m==Motors::Rear?"Rear only":"Front only";
    }
    static constexpr auto name(Clutches d){
        return d==Clutches::Open?"Open":d==Clutches::Both?"Both axles":d==Clutches::Rear?"Rear only":"Front only";
    }
    bool operator==(const DriveKit&)const=default;
};
static_assert(sizeof(DriveKit)==1);

// Wheel speeds are in rad/s. u is the unconstrained speed including tire
// force and half the shaft torque, b the maximum speed loss from the wheel
// brake and rubbing. Transfer q from the left to the right wheel. Solve
// the two brake dead zones together so coupling cannot spin a locked pair.
struct Clutch {
    static double capacity(int axle,double axleNm,double meanSpeed,double oil){
        // Estimated preload and drive/coast ramps for a test clutch pack.
        // On drive the ramp alone allows a 3:1 ratio at the two side gears.
        double load=abs(axleNm);
        double ramp=mix(.25,.105,smooth(0.,900.,-axleNm*meanSpeed));
        return ((axle?86.:60.)+ramp*load)*(1.-.73*smooth(126.,190.,oil));
    }
    static double exchange(double uL,double uR,double bL,double bR,double bound){
        const double mean=.5*approach(uL+uR,0.,bL+bR);
        double q;
        if(mean!=0.)q=(uL-uR-sign(mean)*(bL-bR))*.5;
        else{
            // Both wheels can be held by the brakes. Choose the smallest
            // transfer that puts each wheel inside its own brake limit.
            double low=max(uL-bL,-uR-bR),high=min(uL+bL,-uR+bR);
            q=low>0.?low:high<0.?high:0.;
        }
        return clamp(q,-bound,bound);
    }
    static double heat(double before,double after,double transfer,double bound,double inertia){
        // During slip integrate |torque * relative speed|. For a capture
        // inside this step the static portion adds no heat. Estimate its
        // time from the spare clutch impulse. With only two free rotors
        // the result is exactly their decrease in kinetic energy.
        if(transfer==0.)return 0.;
        double initial=before*sign(transfer),final=max(0.,after*sign(transfer));
        if(initial<=0.){
            // A reversal. Only the part after zero contributes with this sign.
            return final>0.?.5*inertia*abs(transfer)*sq(final)/(final-initial):0.;
        }
        double slip=initial+2.*max(0.,bound-abs(transfer));
        return .5*inertia*bound*(initial+final)*(initial/slip);
    }
};
} // namespace pg
