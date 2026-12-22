#import <CoreHaptics/CoreHaptics.h>
#pragma once
#include "pilot.hpp"
#include "gamepad.hpp"
#include "playback.hpp"
#include "tactile.hpp"
#import <AVFoundation/AVFoundation.h>
#import <GameController/GameController.h>
namespace pg::art {
struct Devices {
    audio::Playback playback;
    GCController* controller=nil;
    Tactile tactile;
    GCRacingWheel* wheel=nil;
    double nextScan=0;
    Gamepad pad;
    ~Devices();
    void poll(Pilot& p);
    void scan(Pilot& p);
    void feedback(Pilot& p);
    void suspend();
};
Key mapKey(unsigned short code);
}

