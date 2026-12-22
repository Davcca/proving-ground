#pragma once
#include "mesh.hpp"
#include "video.hpp"
#include "pace.hpp"
#include "gold_line.hpp"
#include "panel.hpp"
#import <Metal/Metal.h>
#import <MetalKit/MetalKit.h>
#import <AppKit/AppKit.h>
#include <simd/simd.h>
#include <memory>
#include <atomic>
namespace pg::art {
namespace ui {struct PaintList;}
using F4=simd_float4;
using F44=simd_float4x4;
struct Camera {
    V position{4,5,1.44},target{1.37,0,.7},up=Z;
    double fov=44,near=.051,far=8000,shift=0;
    int view=0; // 0 chase, 1 cockpit, 2 hood, 3 orbit, 4 wheel, 5 free exterior, 6 free in cabin
    static constexpr int cabinObserver=6;
    double raise=0.;
};
// Leave the live car visible as it passes a ghost. In a rear-facing
// view the reference can be shown again as soon as the eye is clear.
inline double rivalOpacity(const Camera& cam,const Pose& live,const Pose& ghost){
    constexpr V center{1.37,0.,.71};
    V here=live*center,other=ghost*center;
    V ray=(here-cam.position).flat(),d=(other-here).flat();
    double near=smooth(2.35,3.8,norm(other-cam.position));
    if(cam.view==1||cam.view==2||cam.view==Camera::cabinObserver||norm2(ray)<2.)return near;
    V forward=unit(ray);
    double ahead=smooth(.6,3.95,dot(d,forward));
    double alongside=smooth(1.05,2.38,abs(dot(d,left(forward))));
    return near*max(ahead,alongside);
}
struct SpotView {
    Camera camera;
    Rect box; // normalized output rectangle, top left origin
    int post=-1;
};
struct ExposurePass {
    Rect box{}; // normalised, top left
    int width=0,height=0;
    int index=0,samples=0;
    uint64_t revision=0;
    float chroma=1;
    bool save=false;
};
// A snapshot for this Metal frame. No renderer points into a mutable
// navigator, so a change of destination cannot move an old capture.
struct CabinRoute {
    Location goal=Location::Loop;
    double distance=0.;
    bool arrived=false;
    std::string hint;
    std::vector<V> points;
};
struct Frame {
    std::optional<CabinRoute> directions;
    std::vector<pg::gold::Mark> arrows;
    std::optional<ExposurePass> still;
    Camera camera;
    double now=0;
    double earliestDisplay=0.;
    RGB paint=0xb51b26;
    bool reverseView=false;
    bool mirror=true,garage=false,lamps=true,hideCar=false,sun=true,hud=true,inspection=false,xray=false;
    int detail=1;
    // Negative when a gallery has explicitly supplied a baked display.
    int cabinPage=-1;
    pace::Mode mountainNotes=pace::Mode::Guide;
    bool undamaged=false;
    struct Rigging {std::array<V,4> tie{},anchor{};};
    std::optional<Rigging> rigging;
    int standWheel=-1;
    bool standTire=false;
    bool thermogram=false,flatView=false;
    bool concealPlates=false;
    int damageView=0;
    int barrier=-1;
    double heatRange=.30;
    double exposure=1;
    double inspectionLight=0.;
    double bonnet=0;
    bool service=false;
    int strip=0;
    // Independent positions for the inspection stand, in vehicle axes.
    bool exploded=false;
    std::array<Pose,panelCount> offsets{};
    std::optional<PoseSample> interpolated;
    std::shared_ptr<const Game> preview;
    // The left camera in an input comparison has its own solved car and road.
    // The overview and graph use the whole output once both scenes are drawn.
    std::shared_ptr<const Game> original;
    Camera originalCamera;
    std::optional<SpotView> spot;
    std::optional<Pose> stage;
    Video video{};
};
struct Bitmap {
    size_t width=0,height=0;
    std::vector<uint8_t> bytes;
    Bitmap(size_t w,size_t h);
    void draw(const std::function<void()>& paint,bool clear=true);
    void png(const fs::path& path)const;
    void upload(id<MTLTexture>)const;
};
struct InkVertex {
    float x,y,u,v,rx,ry,cx,cy,radius,border;
    uint32_t color;
};
static_assert(sizeof(InkVertex)==44);
struct ReflectionRange {
    size_t readings=0,invalid=0;
    float peak=0.f;
};
struct Stats {
    double gpu=0,frame=0;
    size_t triangles=0,draws=0,precipitation=0,waterMirrors=0;
    int views=1,mirrorMask=0,rearPixels=0;
    int insetWidth=0,laneRebuilds=0;
    int width=0,height=0,displayW=0,displayH=0,msaa=0,shadow=0,reflection=0,faces=0,mirror=0;
};
// Optional per-command-buffer measurement. The owner can read these
// after ready is set without forcing the CPU to wait for the GPU.
struct FrameClock {
    double start=0,end=0;
    bool valid=false;
    std::atomic<bool> ready=false;
};
struct SkinSurvey {
    struct Point{F3 at,shift,normal;uint32_t code;float cut;};
    std::vector<Point> samples;
    std::vector<uint32_t> faces;
};
// Optional hand-off between the loading worker and the native launch view.
// Only the main thread rasterises the sign atlas. A synchronous renderer
// (offscreen pictures and tests) needs no launch state.
struct ScenePrep {
    enum Step : int { Metal, Materials, Car, Track, Passes, Final, Ready, Count };
    std::atomic<Step> stage{Metal};
    std::atomic<bool> cancelled{false};
    std::array<double,Count> stamps{};
    Bitmap signs;
    ScenePrep();
    void check()const;
    void begin(Step s);
};
class Renderer {
    struct Internal;std::unique_ptr<Internal> impl;
public:
    Renderer(id<MTLDevice>,const fs::path& shader,ScenePrep* prep=nullptr);
    ~Renderer();
    void hud(const Bitmap& map,const std::vector<InkVertex>& background={});
    void typeAtlas(const Bitmap& map,const ui::PaintList& fonts);
    void hud(const std::vector<InkVertex>& triangles,bool onCanvas=false);
    uint64_t hudRevision()const;
    void dash(const Bitmap& map);
    void atlas(const Bitmap&);
    void render(const Game&,const Frame&,id<MTLTexture> output,id<CAMetalDrawable> drawable=nil,bool wait=true,std::shared_ptr<FrameClock> clock={});
    Bitmap capture(const Game&,const Frame&,int w=1600,int h=900);
    // Test instrumentation, after capturing a deformed car. No GPU readback
    // or synchronisation is added to the interactive render loop.
    enum class ScenePath { Full, Bounds, Packed, Opaque, Live, NoContact, DirectTrees };
    void survey(ScenePath path);
    Bitmap takePrint();
    void releasePrint();
    Bitmap instruments()const;
    Bitmap mirrors()const;
    SkinSurvey surface()const;
    ReflectionRange sampleReflections()const;
    const Mesh& bumper()const;
    std::vector<Vertex> fabric()const;
    Stats stats()const;
};
void prepareSigns(Bitmap&);
void drawDisplay(Bitmap&,const Game&);
void displayFace(Bitmap&);
void parkingView(const Car&,Rect,bool cabin);
void instrumentLayer(const Game&,int page,const CabinRoute* trip=nullptr,bool backing=false,pace::Mode notes=pace::Mode::Guide);
}
