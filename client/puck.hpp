#pragma once
#include "triton.hpp"
#include "gripcheck.hpp"
#include <memory>

namespace pg::touch {
// The I/O thread owns the run loop and every IOHIDDevice it opens.
// The game submits a scene and never blocks on a USB transaction.
enum class Mode { Searching, Ready, Starting, Running, Fallback, Ambiguous };
struct StreamStats {
    uint64_t inputs=0,starts=0,stops=0,packets=0,tones=0,rejected=0;
    uint64_t writeErrors=0,low=0,high=0,overruns=0,drops=0,acks=0,ends=0,slots=0,late=0;
    uint64_t paired=0,unpaired=0,shifted=0;
    uint64_t wheelPaired=0,wheelSkipped=0,wheelShifted=0;
    uint64_t postponed=0,expired=0,shaped=0;
    double meanShapedLag=0.,maxShapedLag=0.;
    double meanWheelLag=0.,maxWheelLag=0.;
    uint64_t recovered=0,openings=0;
    uint32_t lastError=0;
    double averageWrite=0,longestWrite=0,largestGap=0,firstWrite=0,lastWrite=0;
    double meanAccentLag=0,maxAccentLag=0;
    double meanShiftedLag=0,maxImmediateLag=0;
    double recoveryGap=0;
    double meanOpening=0.,maxOpening=0.;
    // Silent bench only. The first write carrying each grip stroke.
    struct Stroke {
        uint64_t count=0,crisp=0,received=0,deferred=0;
        double when=0.;
        int suppressedAt=0;
        Cue kind=Cue::None;
    };
    Stroke testStroke[2]{};
    uint64_t testLock[2]{};
};
struct Status {
    Mode mode=Mode::Searching;
    triton::Axes axes{};
    double centered=0.;
    double sampledAt=0.,inputAge=0.;
    bool wired=false,sensor=false;
    GripResult check{};
    Display display{};
    StreamStats stats{};
    bool direct()const{return mode==Mode::Ready||mode==Mode::Starting||mode==Mode::Running;}
    // A missed haptic deadline does not change the steering calibration.
    bool hasAxes()const{return (direct()||mode==Mode::Fallback)&&sampledAt>0.&&inputAge<=.035;}
};
// The hardware smoke test uses the same stream clock, IOHID paths and
// feedback parser. Its final stage replaces all samples with silence and
// will only send muted output, regardless of what the test synthesizes.
class Puck {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    enum class Output { Game, SilentCheck, SilentGapCheck };
    explicit Puck(Output);
    ~Puck();
    Puck(const Puck&)=delete;
    Puck& operator=(const Puck&)=delete;
    Status status()const;
    Status status(triton::History* axes,triton::SignalTrace* trace=nullptr)const;
    void play(const Scene&,double padGain=1.,double triggerGain=0.);
    void compare(unsigned session,double gain);
    void stop();
};
} // namespace pg::touch
