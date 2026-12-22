#pragma once
#include "puck.hpp"
#import <CoreHaptics/CoreHaptics.h>
#import <GameController/GameController.h>
namespace pg::art {
class Pilot;
// Native controller adapter. Only the USB worker performs IOHID writes.
// The Apple engines are a fallback for other pads and unavailable ports.
class Tactile {
    struct Channel {
        CHHapticEngine* engine=nil;
        id<CHHapticPatternPlayer> player=nil;
        void open(GCDeviceHaptics*,GCHapticsLocality);
        void pulse(touch::Motion);
        void cancel(bool release=false);
    };
    Channel channels[4]{};
    int count=0;
    std::unique_ptr<touch::Puck> link;
    touch::Puck::Output output;
    touch::Synth synth;
    touch::Trigger buttons[2]{};
    touch::Status state;
    GCDeviceHaptics* api=nil;
    double sent=-1.;
    unsigned epoch=0;
    bool connected=false,apple=false,found=false;
    void core();
    void fallback(Pilot&,const touch::Scene&,touch::Display);
public:
    explicit Tactile(touch::Puck::Output mode=touch::Puck::Output::Game):output(mode){}
    ~Tactile();
    void bind(GCController*);
    void read(Pilot&);
    void run(Pilot&,bool active);
    void stop();
    touch::Status status()const{return link?link->status():touch::Status{};}
};
} // namespace pg::art
