#pragma once
#include "model.hpp"

namespace pg::rolling {
// All measurements stay outside the integrator. Replay scrubbing resets
// the edge detector. Stopping a wheel in contact cannot repeat a stroke.
struct Impacts {
    double phase=0.,leak=0.;
    double release=0.,beat=0.;
    bool carrying=false;
    void read(const Corner& w,bool continuous){
        release=beat=0.;
        auto& t=w.tire;
        const double turn=wrap(w.phase-phase),added=t.leak-leak;
        const bool attached=!w.detached,loaded=attached&&w.load>100.;
        if(continuous&&attached&&leak<.001&&added>.001&&t.kPa>10.)
            release=sqrt(sat(added/.103))*sqrt(sat(t.kPa/245.));
        if(continuous&&carrying&&loaded&&abs(turn)>.0001&&abs(turn)<.82*pi){
            // A flat spot is fixed on the tread. The solver samples 32
            // sectors in wheel angle. Isolate the strongest local deficit,
            // not the total wear of a uniformly worn tire.
            int k=0;
            double sum=0.;
            for(int j=0;j<int(t.flats.size());j++){
                sum+=t.flats[j];
                if(t.flats[j]>t.flats[k])k=j;
            }
            double flat=max(0.,t.flats[k]-sum/t.flats.size());
            double defect=smooth(.000012,.00024,flat);
            double runout=smooth(.0004,.007,t.runout);
            double fold=smooth(172.,24.,t.kPa);
            double depth=max({defect,.89*runout,.80*fold});
            if(depth>0.){
                // If the casing has collapsed, use one fold per turn.
                // A localized bald patch or bent rim has its own phase.
                double at=defect>=depth?Tire::sectorCenter(k):.89*runout>=.80*fold?-.5*pi:0.;
                double crossed=wrap(w.phase-at);
                if(turn>0.?crossed>=0.&&crossed<turn:crossed<=0.&&crossed>turn){
                    double landing=sqrt(sat(w.load/4550.))*smooth(1.,23.,abs(w.omega));
                    beat=landing*depth;
                }
            }
        }
        phase=w.phase;leak=t.leak;carrying=loaded;
    }
};

// One tread row generates one pair of stud contacts or a pair of opposed
// lugs. The high frequency clock runs on the audio thread, independently
// of the rate at which the callback receives changes in wheel speed.
struct Pattern {
    double hz=0.,metal=0.,rubber=0.;
    explicit Pattern(const Corner& w){
        if(w.detached||w.load<1.||w.compound==Compound::Road)return;
        double drum=abs(w.omega)/(2*pi);
        double velocity=drum*2.*pi*spec::radius;
        double strength=sqrt(sat(w.load/4400.))*smooth(.08,1.9,velocity);
        double depth=0.,support=0.;
        for(auto& b:w.tire.band){
            double portion=b.load/max(1.,w.load);
            double hardness=0.;
            switch(b.surface){
                case Surface::Mud:case Surface::Snow:case Surface::Grass:hardness=.045;break;
                case Surface::Gravel:hardness=.35;break;
                case Surface::Ice:hardness=.43;break;
                case Surface::Water:hardness=.24;break;
                case Surface::Wet:hardness=.61;break;
                default:hardness=1.;break;
            }
            support+=portion*hardness;
            depth+=portion*pg::rubber::blocks(b.depth);
        }
        strength*=sat(support);
        depth=sat(depth);
        if(w.compound==Compound::Studded)metal=strength*depth;
        double edge=strength*(.1+.9*depth);
        switch(w.compound){
            case Compound::Trail:hz=37.*drum;rubber=edge;break;
            case Compound::Winter:case Compound::Studded:hz=64.*drum;rubber=.27*edge;break;
            case Compound::Track:hz=54.*drum;rubber=.085*edge;break;
            default:break;
        }
    }
};
} // namespace pg::rolling
