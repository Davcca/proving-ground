#pragma once
#include <algorithm>
#include <cstddef>

namespace pg::art {
// Input, physics and haptic pickup run together on the main queue. A second
// callback between Metal draws avoids waiting out an entire refresh interval
// before delivering the next tire or pedal sample. Each callback consumes
// only its own elapsed time. The camera gets the interval between images.
struct DriveClock {
    static constexpr double period=.004;
    double sampled=0.,drawn=0.;
    bool heartbeat(double now)const{
        return drawn>0.&&now-drawn<.10&&now-sampled>=.001;
    }
    double consume(double now){
        double elapsed=sampled>0.?std::max(0.,now-sampled):0.;
        sampled=std::max(sampled,now);return elapsed;
    }
    double draw(double now){
        double elapsed=drawn>0.?std::clamp(now-drawn,0.,.10):0.;
        drawn=std::max(drawn,now);return elapsed;
    }
    bool defer(double now,std::size_t queued)const{
        // During contact, a display callback can arrive just after the
        // previous image. Keep the time for the solver when it is behind.
        return drawn>0.&&now-drawn<(queued>=2?.020:.0065);
    }
    static double allowanceMS(double due){
        return due<.011?5.2:due<.018?7.4:10.85;
    }
};
}
