#pragma once
#include "sound.hpp"
#include <memory>

namespace pg::audio {
// The game owns one publisher. The audio callback is the sole reader of
// the synthesizer inbox and the sole owner of its filters and envelopes.
class Playback {
    struct Service;
    std::shared_ptr<Service> worker;
    uint64_t requestedRoute=0;
    bool wanted=false;
    double retry=0.;
public:
    Playback();
    ~Playback();
    Playback(const Playback&)=delete;
    Playback& operator=(const Playback&)=delete;
    Synth& synth();
    void update(bool listen,double now);
    void suspend();
    bool requested()const{return wanted;}
    struct Stats {
        uint64_t buffers,starts,pauses,connections;
        bool rendering,ready,failed;
    };
    Stats status()const;
    // Force a new output format on the next active update. Also used
    // by the silent hardware check without changing the Mac's route.
    void routeChanged();
};
}
