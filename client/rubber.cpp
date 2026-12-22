#include "haptics.hpp"
#include "contact_wave.hpp"
#include "tirefeel.hpp"

namespace pg::touch {
void Synth::TireVoice::follow(const Levels& f,const Levels& r){
    // Share one stroke when two tires on the same side break away.
    // Avoid two independent pulse trains beating against one another.
    auto intervention=[](const Levels& l){
        return smooth(.003,.052,max(l[Valve],l[Cut]));
    };
    auto weight=[&](const Levels& l){
        // A cut on one axle must not silence the other axle or take
        // away lateral information while cornering on the throttle.
        return TireFeel::intensity(l[Edge],l[Scrub],l[Spin]*(1.-.955*intervention(l)));
    };
    double a=weight(f),b=weight(r);
    const auto& dominant=a>=b?f:r;
    level=max(a,b)+.16*min(a,b);
    fore=a/max(.001,a+b);
    support=lostFront>=.5?f[PatchLoad]:r[PatchLoad];
    if(support<.38)sliding=false;
    depth=max(f[SlipDepth],r[SlipDepth]);
    // Authored examples without a simulated contact use their cue level.
    if(!f[SlipHz]&&!r[SlipHz])depth=level;
    frequency=clamp(dominant[SlipHz],5.,28.);
    double lateral=dominant[Scrub],spin=dominant[Spin]*(1.-.955*intervention(dominant));
    if(max(spin,lateral)<.62*dominant[Edge]){
        wanted=Approach;
        frequency=clamp(frequency,5.,12.);
    }else if(spin>lateral)wanted=dominant[Skid]>.5?Lock:SpinUp;
    else wanted=a>=b?Wash:Loose;
    // At high slip rates leave room for the actuator to settle. Preserve
    // the approach rhythm and the slower rate of a locked wheel.
    if(frequency>12.&&wanted!=Lock)frequency=12.+.72*(frequency-12.);
    if(!dominant[SlipHz])frequency=wanted==Approach?8.:16.;
}

bool Synth::TireVoice::advance(){
    if(age<rate)++age;
    if(padAge<rate)++padAge;
    bool live=depth>(active?.042:.106)&&level>.003;
    if(live){
        rest=0;
        // Do not wait out a slow approach beat when the tire lets go.
        if(!active||(approaching&&wanted!=Approach))cycle=stepSize;
        active=true;
        approaching=wanted==Approach;
        cycle+=frequency/rate;
    }else if(active&&++rest>=rate*28/1000){
        active=false;cycle=0.;
    }
    if(sliding&&(!live||approaching)){
        if(++settled>rate*75/1000)sliding=false;
    }else settled=0;
    return live&&cycle>=stepSize;
}

bool Synth::TireVoice::together(const TireVoice& other)const{
    // A sliding axle can have a spinning inside tire and a scrubbing
    // outside one. When rates converge, align their strokes but preserve
    // each hand's load and waveform. Never pull a warning or a single
    // locked wheel into the other hand's rhythm.
    return wanted!=Approach&&other.wanted!=Approach&&
           (wanted==Lock)==(other.wanted==Lock)&&
           active&&other.active&&!rest&&!other.rest&&abs(frequency-other.frequency)<1.5&&
           min(age,other.age)>=rate*34/1000;
}

double Synth::TireVoice::step(bool due,double occupied,double stereo,bool crisp){
    bool recovery=sliding&&settled>=rate*28/1000;
    if((due||recovery)&&age>=rate*34/1000&&occupied<.46){
        auto kind=recovery?Hook:wanted;
        double strength=level;
        if(recovery){
            // A light opposite stroke on *loaded* recovery only. No
            // queued pulse on a jump, a detached wheel or a muted group.
            sliding=false;cycle=0.;
            strength=support>.85?.52*initial:0.;
        }else{
            if(kind!=Approach&&depth>.43){
                sliding=true;lostFront=fore;
                initial=level;
            }
            // Small differences in contact length keep the tread from
            // turning into a fixed synthetic buzz on a sustained slide.
            auto noise=[&](){
                random^=random<<13;
                random^=random>>17;
                random^=random<<5;
                return int32_t(random)*(1./2147483648.);
            };
            cycle=0.;
            stepSize=1.+noise()*(kind==Approach?.055:.115);
            strength*=1.+noise()*.072;
        }
        if(strength>.003){
            age=0;
            lastFront=recovery?lostFront:fore;
            // Each wave returns to zero before the next can start.
            // Limit the whole command, including both return lobes.
            // Compress the two sides together. Independent saturation
            // made the unloaded inside tire as strong as the outside one
            // with both level controls high. A release stands on its own.
            double peak=recovery?strength:max(strength,stereo);
            volume=.72*std::tanh(peak*1.14)*(strength/peak);
            if(kind==SpinUp||kind==Lock)volume*=.88;
            // Commit the profile for a complete stroke at a time. Both
            // use the same contact thresholds, spatial panning and clock.
            if(kind==Lock||kind==Hook)volume=-volume;
            if(!crisp){
                if(kind==Approach||kind==Hook)wave=contact::classicLight;
                else wave=contact::classicHeavy;
            }else switch(kind){
                case Approach:wave=contact::tick;break;
                case Wash:wave=contact::brush;break;
                case Loose:wave=contact::catchGrip;break;
                // Match the peak of the shorter tire strike with the
                // two-mode pedal shape at a lower command amplitude.
                case SpinUp:wave=contact::snap;volume*=.86;break;
                case Lock:wave=contact::catchGrip;break;
                case Hook:wave=contact::tick;break;
            }
            // The first scrub and widely spaced accents localize the
            // front axle at the thumb. Keep the gaps between them quiet.
            if(padAge>=rate*112/1000&&lastFront>.31&&abs(volume)>.065){
                double gain=min(.72,abs(volume)*(.40+.86*lastFront));
                pad=Pad::snap(gain);
                padAge=0;
            }
        }
    }
    return age<int(wave.size())?wave[age]*(volume/16384.):0.;
}
} // namespace pg::touch
