#include "sound.hpp"
#include "soil_feel.hpp"

namespace pg::audio {
void Mix::addCompaction(const State& a){
    for(int i=0;i<4;i++){
        auto type=a.wheels[i].material;
        if(!soil::loose(type))continue;
        int lane=type==Surface::Snow?PackSnowL:type==Surface::Mud?PackMudL:PackStoneL;
        v[lane+i%2]+=.64*SoilFeel(a,i).strength;
    }
}

double Bandpass::sample(double input,double frequency,double damping,double dt,double kick){
    // Bilinear transform with a bounded approximation to tan(pi f / fs).
    // The white input is uniform on [-1,1]. Normalise its passband energy
    // so the level doesn't depend on pitch or on the hardware sample rate.
    const double w=pi*min(.32,frequency*dt);
    const double g=w*(1.-w*w/15.)/(1.-.4*w*w);
    const double a=1./(1.+g*(g+damping));
    const double normalize=sqrt(3.*damping/(g*a));
    band+=kick/normalize;
    const double b=(band+g*(input-low))*a;
    low+=2.*g*b;
    band=2.*b-band;
    return normalize*b;
}

double DriveUnit::sample(int axle,double hz,double torque,double rate,double dt,double noise){
    // Signed mechanical power distinguishes a motor driving backwards
    // from one being driven by the wheels. Coasting has no powered tone.
    double load=abs(torque);
    slowHz+=(hz-slowHz)*dt*rate*6.;
    slowTorque+=(load-slowTorque)*dt*rate*4.;
    double rising=sat((load-slowTorque)*2.8);
    double sweep=sat(abs(hz-slowHz)/4.2);
    double weight=load*smooth(1.5,17.,hz);
    bool regen=torque<0.;
    double pitch=hz*rate;
    // The axles have separate orders. Avoid doubling the same close
    // partial on both shafts, which produced a strong beat in a turn.
    double order=pitch*(axle?4.:6.);
    phase+=2.*pi*min(.42/dt,order)*dt;
    if(phase>2.*pi)phase-=2.*pi;
    double shaft=bearing.sample(noise,53.+pitch*1.52,.62,dt);
    double stator=field.sample(noise,42.+order,.108,dt);
    double gear=mesh.sample(noise,90.+pitch*(axle?10.:13.),.18,dt);
    // Keep a brief clean edge on a torque change. At sustained speed
    // the broader mechanical modes dominate even at high shaft speed.
    double presence=(.07+.76*sweep+.28*rising)*smooth(2050.,1040.,order);
    double partial=sin(phase)*presence;
    double whirr=(.0065*shaft+.0060*stator+.0037*gear)*(.72+.28*sweep+.32*rising);
    if(regen)whirr=.0039*shaft+.0051*stator+.0024*gear;
    return weight*(whirr+(regen?.0065:.014)*partial);
}

double RoadVoice::random(){
    seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;
    return double(seed)/2147483648.-1.;
}

double RoadVoice::Variation::next(double distance,RoadVoice& source){
    progress+=distance*scale;
    if(progress>=1.){
        progress-=1.;
        from=to;to=source.random();
        scale=1.+.64*source.random();
    }
    return mix(from,to,progress*progress*(3.-2.*progress));
}

RoadVoice::Output RoadVoice::sample(const Mix& m,int j,double rate,double dt,double common){
    using M=Mix;
    Output out;
    auto level=[&](int lane){return double(m[lane+j]);};
    double speed=level(M::TravelL),fast=sat(speed/36.);
    double step=dt*rate;
    double stretch=patch.next(step*(.52+speed*.33),*this);
    double texture=grain.next(step*(2.5+speed*2.7),*this);
    double chatter=flutter.next(step*(13.+speed*6.),*this);
    out.wind=gust.next(step*(.75+m[M::Wind]*2.1),*this);
    // Random contacts per second, scaled by the rate of travel or slip.
    // Random polarity avoids a train of unipolar impulses at high speed.
    auto hit=[&](double perSecond){
        return random()+1.<2.*perSecond*step?random():0.;
    };
    double speedPitch=.74+.26*rate;
    double soft=.69*common+.72*random();
    double rumble=floor.sample(soft,(69.+fast*38.)*speedPitch,.69,dt);
    double belt=wall.sample(random(),(173.+fast*65.+16.*stretch)*speedPitch,.52,dt);
    double hum=rubber.sample(random(),(455.+fast*340.+36.*texture)*speedPitch,.87,dt);
    double treadAir=tread.sample(random(),(1040.+fast*510.+110.*texture)*speedPitch,.70,dt);
    double fine=mist.sample(random(),(3190.+370.*stretch)*speedPitch,.84,dt);
    // Rubber flex, air escaping the grooves and road texture have
    // different bandwidths. Only the lowest band couples across the car.
    double weight=.020*rumble+.015*belt;
    out.road=level(M::RollL)*weight*(1.+.12*stretch+.052*texture);
    out.road+=level(M::PavedL)*(.012*hum+.009*treadAir+.0032*fine)*
              (1.+.18*stretch+.096*texture+.052*chatter);

    double hard=level(M::HardL),rock=level(M::StoneL);
    if(hard+rock>.00001){
        double joint=hit(5.+speed*3.1);
        double knock=paver.sample(random(),(131.+38.*texture)*speedPitch,.39,dt,6.8*joint);
        out.road+=hard*(.025*knock+.009*belt+.006*treadAir);
        out.road+=rock*(.011*knock+.022*hum+.010*fine)*(1.+.23*texture);
    }
    double wet=level(M::WetL),pool=level(M::PoolL);
    waterLine+=(pool-waterLine)*step*9.;
    if(wet>.00001||pool>.00001){
        // A short bow wave grows only when entering deeper water.
        double entry=max(0.,pool-waterLine);
        double drops=spray.sample(random(),(2270.+510.*texture)*speedPitch,.61,dt,5.*hit(480.+speed*34.));
        out.road+=wet*(.018*drops+.014*fine+.013*treadAir)*(1.+.14*texture);
        out.road+=(pool+2.6*entry)*(.035*hum+.027*belt+.017*drops+.009*fine);
    }
    double edge=level(M::EdgeL),slip=level(M::LeftSkid);
    double ice=level(M::IceL),skate=level(M::FrostL);
    if(edge+slip+ice+skate>.00001){
        double pitch=max(120.,level(M::SlipPitchL)*rate*(1.+.091*texture+.036*chatter));
        double squeal=scrub.sample(random(),pitch,.105+.046*texture,dt);
        double rasp=whistle.sample(random(),1590.*speedPitch+.44*pitch,.24,dt,3.*hit(290.));
        out.road+=ice*(.006*rasp+.0036*fine);
        out.tire+=edge*(.012*hum+.008*treadAir+.005*squeal)+
                  slip*(.039*squeal+.016*treadAir+.012*rasp+.009*fine)*(1.+.14*chatter)+
                  skate*(.020*rasp+.018*fine+.011*treadAir);
    }

    // A clump fractures into many small cracks. The soft compression
    // rises and falls more slowly than the sharp crust. At speed the
    // footprints overlap and the tire throws a continuous veil of snow.
    double powder=level(M::PowderL),packed=level(M::PackSnowL),plow=level(M::SnowSlipL);
    if(powder+packed+plow>.00001){
        double fracture=hit(3.2+speed*1.12+packed*8.+plow*11.);
        snowBurst*=1.-step*(25.+speed*.51);
        if(fracture){
            snowBurst=min(1.44,.68*snowBurst+.38+abs(fracture));
            snowPitch=1.+.26*random();
        }
        snowPress+=(snowBurst-snowPress)*step*215.;
        double squeeze=flex.sample(random(),(213.+79.*snowPress+42.*texture)*speedPitch,.72,dt);
        double snap=hit(155.+snowPress*1920.);
        double crack=crust.sample(.67*random(),930.*snowPitch*speedPitch,.46,dt,5.1*snap);
        double frost=flake.sample(.48*random(),3200.*snowPitch*speedPitch,.48,dt,10.5*snap);
        double crunch=(.019*squeeze+.010*crack+.006*frost)*(.64+.81*snowPress);
        double powderAir=(.006*hum+.007*treadAir+.004*fine)*(.61+fast+.27*texture);
        out.road+=(powder+.97*packed)*(crunch+powderAir);
        out.tire+=plow*(.56*crunch+.013*hum+.007*fine);
    }else snowBurst=snowPress=0.;

    // Mud loads slowly, then releases from the tread in soft, wet
    // clumps. The hollow resonance moves as the air pocket closes.
    double mud=level(M::MudL),knead=level(M::PackMudL),spin=level(M::MudSlipL);
    if(mud+knead+spin>.00001){
        double clump=hit(2.1+speed*.55+5.*knead+9.*spin);
        mudBurst*=1.-step*(16.+speed*.36);
        if(clump){
            mudBurst=.61+.69*abs(clump);
            mudPitch=1.+.33*random();
        }
        mudPress+=(mudBurst-mudPress)*step*176.;
        double suck=squish.sample(random(),(147.+138.*mudPress)*speedPitch*mudPitch,.55,dt,4.*clump);
        double spit=hit(64.+mudPress*357.);
        double pop=bubble.sample(.46*random(),(1290.-553.*mudPress)*speedPitch*mudPitch,.33,dt,8.2*spit);
        double slop=.019*suck*(.54+mudPress)+.012*pop+.012*belt+.008*hum;
        slop+=(.010*fine+.011*treadAir)*(.37+mudPress+.22*texture);
        out.road+=(mud+1.13*knead)*slop;
        out.tire+=spin*(.72*slop+.009*treadAir+.005*fine);
    }else mudBurst=mudPress=0.;

    double stones=level(M::LooseL)+level(M::PackStoneL),scatter=level(M::ShaleL);
    if(stones+scatter>.00001){
        // Dense grit underfoot and rarer stone strikes on the arch.
        double chip=hit(70.+speed*29.+scatter*250.);
        double strike=hit(4.+speed*.62+scatter*18.);
        if(strike)stonePitch=1.+.54*random();
        double ticks=grit.sample(.62*random(),(3660.+780.*texture)*speedPitch,.47,dt,14.*chip);
        double impact=arch.sample(0.,1720.*stonePitch*speedPitch,.12,dt,10.*strike);
        double gravel=(.015*ticks+.019*impact+.016*hum+.012*belt+.008*treadAir)*(1.+.25*texture);
        out.road+=stones*gravel;
        out.tire+=scatter*(gravel+.014*fine+.009*treadAir);
    }
    double verge=level(M::GrassL),cut=level(M::GrassSlipL);
    if(verge+cut>.00001){
        double brush=grass.sample(random(),(720.+240.*stretch)*speedPitch,.64,dt,4.*hit(speed*13.));
        double blades=(.016*brush+.007*fine+.009*hum)*(1.+.35*stretch+.26*texture);
        out.road+=verge*blades;
        out.tire+=cut*(blades+.008*treadAir);
    }
    return out;
}
}
