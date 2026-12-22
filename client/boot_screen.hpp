#pragma once
#include "renderer.hpp"

// A self-contained AppKit layer, usable before Metal has made a pipeline.
@interface PGLaunchView : NSView
@property(nonatomic) pg::art::ScenePrep::Step step;
@property(nonatomic,readonly) int paints;
@property(nonatomic,readonly) double firstPaint;
@end

namespace pg::art {
const char* launchLabel(ScenePrep::Step step);
}
