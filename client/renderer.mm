#import "renderer.hpp"
#import <ImageIO/ImageIO.h>
#include "skin.hpp"
#include "rear.hpp"
#include "overlay.hpp"
#include "breakage.hpp"
#include "weather.hpp"
#include "roadfilm.hpp"
#include "woodland.hpp"
#include "blowers.hpp"
#include "pavement.hpp"
#include "meadow.hpp"
#include "chip.hpp"
#include "custom.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "prepare.hpp"
#include <exception>
#include "flat150.hpp"
#include <iostream>
#include <chrono>
#include <future>
#include <stdexcept>
#include <atomic>
#include <cstring>
namespace pg::art {
using namespace std::chrono;
Bitmap::Bitmap(size_t w,size_t h):width(w),height(h),bytes(w*h*4){}
ScenePrep::ScenePrep():signs(boardCols*512,boardRows*128){
    prepareSigns(signs);
}
void ScenePrep::check()const{
    if(cancelled.load())throw std::runtime_error("Loading cancelled");
}
void ScenePrep::begin(Step s){
    check();
    stamps[s]=CACurrentMediaTime();
    stage.store(s);
}
namespace {
CGContextRef makeBitmap(const Bitmap& b){
    CGColorSpaceRef space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    CGContextRef ctx=CGBitmapContextCreate(const_cast<uint8_t*>(b.bytes.data()),b.width,b.height,8,b.width*4,space,
        uint32_t(kCGImageAlphaPremultipliedFirst)|uint32_t(kCGBitmapByteOrder32Little));
    CGColorSpaceRelease(space);
    if(!ctx)throw std::runtime_error("Bitmap allocation failed");
    return ctx;
}
}
void Bitmap::draw(const std::function<void()>& paint,bool clear){
    CGContextRef ctx=makeBitmap(*this);
    if(clear)CGContextClearRect(ctx,CGRectMake(0,0,width,height));
    CGContextTranslateCTM(ctx,0,height);CGContextScaleCTM(ctx,1,-1);
    NSGraphicsContext* cg=[NSGraphicsContext graphicsContextWithCGContext:ctx flipped:YES];
    [NSGraphicsContext saveGraphicsState];[NSGraphicsContext setCurrentContext:cg];
    paint();
    [NSGraphicsContext restoreGraphicsState];
    CGContextRelease(ctx);
}
void Bitmap::upload(id<MTLTexture> tex)const{
    [tex replaceRegion:MTLRegionMake2D(0,0,width,height) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:width*4];
}
void Bitmap::png(const fs::path& path)const{
    if(!path.parent_path().empty())fs::create_directories(path.parent_path());
    CGContextRef ctx=makeBitmap(*this);
    CGImageRef img=CGBitmapContextCreateImage(ctx);
    CGContextRelease(ctx);
    if(!img)throw std::runtime_error("PNG image allocation failed");
    NSURL* url=[NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
    CGImageDestinationRef dest=CGImageDestinationCreateWithURL((__bridge CFURLRef)url,CFSTR("public.png"),1,nullptr);
    if(!dest){CGImageRelease(img);throw std::runtime_error("Can't create PNG");}
    CGImageDestinationAddImage(dest,img,nullptr);
    bool ok=CGImageDestinationFinalize(dest);
    CFRelease(dest);CGImageRelease(img);
    if(!ok)throw std::runtime_error("Writing PNG failed");
}
namespace {
using Texture=id<MTLTexture>;
using Pipeline=id<MTLRenderPipelineState>;
using Enc=id<MTLRenderCommandEncoder>;
using Command=id<MTLCommandBuffer>;
constexpr MTLPixelFormat probeFmt=MTLPixelFormatRGBA16Float;
constexpr MTLPixelFormat colorFmt=MTLPixelFormatBGRA8Unorm,depthFmt=MTLPixelFormatDepth32Float;
F4 vec(V v,double k=0){return {(float)v.x,(float)v.y,(float)v.z,(float)k};}
F4 rgb(RGB c){return {(c>>16)/255.f,((c>>8)&255)/255.f,(c&255)/255.f,1};}
F44 matrix(Pose p){return {vec(p.r.a),vec(p.r.b),vec(p.r.c),vec(p.p,1)};}
struct Uniforms {
    F44 clip,shadow,farShadow;
    F4 eye,sun,right,up,forward,paint,lights,car,carX,carY,settings;
    F4 panes[7],crash,lamps,ages[2],stage,silhouette[3],outage;
    F4 extent,foot[18],shape[18],ground,atmosphere,curbs,inspectionLight,weather,motion,plane,blades;
    F4 lane,materials[2],passLimits,trailLimits,trailZones[8],plateTravel[2],beltTravel[8];
    F4 contact,tireCenter[4],tireAxle[4],photo;
    F4 filmInfo,film[panelCount*4],projector[6],beamLens,beamScale,flood;
    // Micrometres lost to lockup. One ushort4 per angular bin in View.
    uint16_t wear[Tire::sectors][4];
    static_assert(Tire::sectors==32);
};
static_assert(panelCount==15);
static_assert(sizeof(Uniforms)<=4096&&panelCount-1+4<=18);
// Fit a soft contact shadow to the deformed, projected outline. Low
// points carry more weight. A door standing on edge should cast a thin
// line, whereas one that has fallen flat shades its entire footprint.
void floorContact(Uniforms& view,const State& car,V center,M axes){
    auto& hit=car.shell.impactFrame;
    Pose ground{center,axes};
    int count=0;
    auto store=[&](V at,V axis,double length,double width,double strength,double radius){
        view.extent.y=max(view.extent.y,float(norm(at.flat())+radius+2.7));
        if(strength<.005)return;
        view.foot[count]={float(at.x),float(at.y),float(1./length),float(1./width)};
        view.shape[count]={float(axis.x),float(axis.y),float(strength),float(radius)};
        count++;
    };
    for(int k=1;k<panelCount;k++)if(hit.moves(Panel(k))){
        auto& m=hit.parts[k];
        auto& shape=frameDef().parts[k];
        V mid=ground.local(m.pose.p);
        M r=axes.transpose()*m.pose.r;
        V first{};
        double xx=0,yy=0,xy=0,weight=0,height=100.;
        for(auto& q:shape.outline){
            V v=r*(q.position(hit)-m.center);
            double z=max(0.,mid.z+v.z);
            double w=1./sq(.11+z);
            first+=v*w;weight+=w;height=min(height,z);
            xx+=w*v.x*v.x;xy+=w*v.x*v.y;yy+=w*v.y*v.y;
        }
        if(weight<=0)continue;
        V mean=first/weight;
        xx=xx/weight-sq(mean.x);yy=yy/weight-sq(mean.y);xy=xy/weight-mean.x*mean.y;
        double ray=.5*std::atan2(2.*xy,xx-yy);
        double trace=.5*(xx+yy),delta=.5*std::hypot(xx-yy,2.*xy);
        double blur=.043+.51*height;
        double x=blur+1.53*sqrt(max(0.,trace+delta)),y=blur+1.53*sqrt(max(0.,trace-delta));
        store(mid+mean,heading(ray),x,y,.87/(1.+8.*height),2.1*x);
    }
    for(auto& w:car.wheels)if(w.detached){
        V axle=axes.inv(w.freeAxis);
        double factor=norm(axle.flat());
        double lift=abs(axle.z)*.115+factor*w.rad;
        V p=ground.local(w.freePos);
        double z=max(0.,p.z-lift),blur=.04+z*.44;
        store(p,unit(cross(axle,Z),X),.28+blur,.11+.185*abs(axle.z)+blur,.94/(1.+9.*z),.8+blur);
    }
    view.extent.x=count;
}
struct ToolShape {F4 at,x,y,z,extent;};
struct PanelTransform {
    F44 pose{};
    F4 plane{},motion{};
};
struct Buckle {
    F4 hood[17],front,back,mode,tires[4];
    PlateCurves plates{};
    F4 axles[4],frontEdge[23];
    F44 housings[2];
    F4 plateTilt;
    F4 modules[4];
    F4 returns[4];
    ToolShape dies[5];
    F4 flats[Flat150::count-1];
    F4 arches[4][9];
    F4 beam[15];
};
static_assert(sizeof(PlatePoint)==16&&sizeof(Buckle)<4096);
struct PerMesh {
    F44 transform=matrix({});
    F4 params={0,0,0,1};
    F4 plane={0,0,1,.32};
    F4 tire={};
    F4 pinch={};
    F4 rimDent={},fixture={},rubber={.0071f,.0071f,.0071f,0};
    F4 thermogram={};
};
struct Joint {F4 offset,scratch;};
struct Source {F4 offset,scratch,track;};
struct Imprint {F4 center,axis,normal;};
// Opaque groups can use a fragment function with no discard instruction.
// Keep the original primitive order, including coplanar decals. Cut edges,
// torn panels, broken lights and transparent windows always take the full path.
bool needsMask(const Vertex& v){
    switch(int(v.kind)){
        case Plate: case TyreLetter: case Board: case Glass: case BlackGlass:
        case Foliage: case GrassTip: case Particle: case Spray:return true;
        case Led: case Indicator: case Cover: case Tail: case Brake:
        case Chrome: case Lens: case Reverse:return (v.weights&255)==9||(v.weights&255)==10;
        default:return false;
    }
}
struct Batch {
    id<MTLBuffer> verts=nil,indices=nil;
    size_t count=0;
    struct Range {size_t end;bool masked,body;};
    std::vector<Range> sections;
    void partition(const Mesh& mesh){
        sections.clear();
        for(size_t i=0;i<mesh.indices.size();i+=3){
            bool mask=needsMask(mesh.vertices[mesh.indices[i]])||needsMask(mesh.vertices[mesh.indices[i+1]])||
                      needsMask(mesh.vertices[mesh.indices[i+2]]);
            bool painted=mesh.vertices[mesh.indices[i]].kind==float(Body)&&
                         mesh.vertices[mesh.indices[i+1]].kind==float(Body)&&
                         mesh.vertices[mesh.indices[i+2]].kind==float(Body);
            if(sections.empty()||mask!=sections.back().masked||painted!=sections.back().body)
                sections.push_back({i+3,mask,painted});
            else sections.back().end=i+3;
        }
    }
};
struct Pass {
    Pipeline lane=nil,referenceLane=nil;
    Pipeline sky=nil,road=nil,worked=nil,opaque=nil,solid=nil,rigid=nil,transparent=nil,fall=nil,glint=nil;
    Pipeline ridge=nil,forest=nil,leafMask=nil,singlePassTrees=nil,paint=nil,blades=nil;
};
struct Coverage {
    const Pass* pass;
    Pipeline active=nullptr;
    void select(Enc e,bool solid,bool fixed=false,bool body=false){
        if(!pass)return;
        auto p=!solid?pass->opaque:body?pass->paint:fixed?pass->rigid:pass->solid;
        if(p==active)return;
        [e setRenderPipelineState:p];active=p;
    }
};
// The sector radius sets the original streaming distance. Actual vertex
// bounds tell us which continuous runs of triangles can reach this view.
// Split only very large runs. The surviving indices stay in draw order.
struct StaticRun {
    F4 center,radius;
    uint32_t first,count;
    bool masked=false,ridge=false;
};
struct Region:Sector { uint32_t begin,end; };
struct ClipSides {
    F44 matrix,absolute;
    F4 camera;
    ClipSides(const Uniforms& u,bool shadow){
        // The four inequalities are x+w, w-x, y+w and w-y. Include the
        // view shift and the snapped orthographic shadow translation.
        for(int i=0;i<4;i++){
            F4 c=u.clip.columns[i];
            F4 edges=F4{c.x,-c.x,c.y,-c.y}+c.wwww;
            matrix.columns[i]=edges;absolute.columns[i]=simd_abs(edges);
        }
        camera=shadow?F4{}:F4{u.eye.x,u.eye.y,u.eye.z,0};
    }
    bool outside(const StaticRun& run)const{
        auto center=simd_mul(matrix,run.center-camera);
        auto radius=simd_mul(absolute,run.radius);
        return simd_any(center+radius<0.f);
    }
};
struct Assets {
    std::array<Batch,TireSet::count> tires;
    Batch world,shell,cabin,windows,wheel,brakes[2],discs[2],hardware,seats,dash,steer;
    size_t nose=0,tub=0,hood=0,bay=0,lock=0,struts=0,lenses=0;
    size_t groundEnd=0;
    bool shellFits=false;
    id<MTLBuffer> groundVerts=nil,referenceVerts=nil;
    std::array<Batch,woodland::species+1> crowns;
    Batch cabinet,impeller;
    woodland::Forest forest;
    Batch grass;
    id<MTLBuffer> grassRoots=nil;
    std::array<uint32_t,3> grassCount{};
    std::vector<meadow::Patch> grassPatches;
    std::vector<Region> sectors;
    std::vector<StaticRun> ranges;
    void indexWorld(const World& world){
        auto& mesh=world.mesh;
        for(auto& sector:world.chunks){
            Region region{sector,uint32_t(ranges.size()),0};
            const auto finish=sector.index+sector.count;
            constexpr uint32_t span=3*1536;
            for(uint32_t first=sector.index;first<finish;first+=span){
                F4 lo=1.e10f,hi=-1.e10f;
                uint32_t last=std::min(first+span,finish);
                bool masked=false,ridge=sector.group==4||sector.group==passRoad||sector.group==passDistant;
                for(uint32_t i=first;i<last;i++){
                    const auto& vertex=mesh.vertices[mesh.indices[i]];
                    masked|=needsMask(vertex);
                    ridge&=vertex.kind==float(Hill);
                    auto& p=vertex.p;
                    auto v=F4{p.x,p.y,p.z,1.f};
                    lo=simd_min(lo,v);hi=simd_max(hi,v);
                }
                // Adjustable curb paint can move vertically by 97 mm.
                // Keep extra margin for single-precision transforms.
                ranges.push_back({(hi+lo)*.5f,(hi-lo)*.5f+F4{.03f,.03f,.13f,0},first,last-first,masked,ridge});
            }
            region.end=uint32_t(ranges.size());
            sectors.push_back(region);
        }
    }
};
struct FrameResources {
    id<MTLBuffer> nodes=nil,ink=nil,instruments=nil,skin=nil,normals=nil,imprints=nil;
    Batch marks,parts,particles,bags,structure,fixture,targets;
    ClothMotion cloth{};
    bool cutouts=false;
};
struct MetricsGPU {std::atomic<double> elapsed=0;};
// Reversed floating-point depth and an eye-relative projection. Millimetre
// panel gaps and chrome badges must survive a kilometre of world offset.
F44 look(V f,V r,V up,double tx,double ty,double z0,double z1,double shift=0,double raise=0){
    V u=r/tx+f*shift,v=up/ty+f*raise,w=f*(-z0/(z1-z0));
    return simd_transpose(F44{vec(u),vec(v),vec(w,z0*z1/(z1-z0)),vec(f)});
}
F44 sunMatrix(V p,V sun,double size,double depth,int cascade){
    V r=unit(cross(sun,Z)),u=unit(cross(r,sun));
    // Snap the cascade center to shadow texels to keep road markings still.
    double grid=2*size/cascade;
    double x=std::round(dot(p,r)/grid)*grid,y=std::round(dot(p,u)/grid)*grid;
    return simd_transpose(F44{vec(r/size,-x/size),vec(u/size,-y/size),vec(-sun/depth,.5+dot(p,sun)/depth),F4{0,0,0,1}});
}
Uniforms projection(Uniforms cam,const Camera& c,double aspect,int type=0){
    V f=unit(c.target-c.position),r=unit(cross(f,c.up),Y),up=unit(cross(r,f),Z);
    double ty=std::tan(c.fov*.5*deg),tx=ty*aspect;
    cam.clip=look(f,r,up,tx,ty,c.near,c.far,c.shift,c.raise);
    cam.eye=vec(c.position,type);cam.right=vec(r*tx);cam.up=vec(up*ty);cam.forward=vec(f-r*(tx*c.shift)-up*(ty*c.raise));
    return cam;
}
Uniforms envView(Uniforms cam,V center,int face){
    const V f[]={X,-X,Z,-Z,-Y,Y};
    const V r[]={Y,-Y,X,X,X,-X};
    const V u[]={Z,Z,Y,-Y,Z,Z};
    cam.eye=vec(center,1);cam.right=vec(r[face]);cam.up=vec(u[face]);cam.forward=vec(f[face]);
    cam.clip=look(f[face],r[face],u[face],1,1,.23,9000);
    return cam;
}
float lattice(int i,int j,int period,int key){
    uint32_t x=uint32_t(i)&(period-1),y=uint32_t(j)&(period-1);
    return noise(x*193939u+y*67163u+key);
}
float valueNoise(double u,double v,int size,int key){
    u*=size;v*=size;int i=int(u),j=int(v);
    double a=smooth(0,1,u-i),b=smooth(0,1,v-j);
    return mix(mix(lattice(i,j,size,key),lattice(i+1,j,size,key),a),mix(lattice(i,j+1,size,key),lattice(i+1,j+1,size,key),a),b);
}
// A tile of fractured aggregate. Store tangent gradients, open joints
// and per-grain reflectance independently. The same stone can range from
// millimetres of exposed aggregate to the metre-wide faces in the quarry.
constexpr int aggregateSize=768;
std::vector<uint8_t> aggregateTile(){
    constexpr int n=aggregateSize,cells=32;
    struct Chip {double h,seam,tone;};
    std::vector<Chip> field(n*n);
    auto pixels=field.data();
    auto queue=dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0);
    dispatch_apply(n,queue,^(size_t row){
        for(int i=0;i<n;++i){
            double u=(i+.5)/n,v=(row+.5)/n;
            double x=u*cells+.18*(valueNoise(u,v,96,454)-.5)+.28*(valueNoise(u,v,32,517)-.5);
            double y=v*cells+.18*(valueNoise(u,v,96,133)-.5)+.28*(valueNoise(u,v,32,87)-.5);
            int xi=int(std::floor(x)),yi=int(std::floor(y));
            double first=8,second=9,g=0,slope=0;
            for(int j=yi-1;j<=yi+1;j++)for(int k=xi-1;k<=xi+1;k++){
                double dx=x-k-.13-.74*lattice(k,j,cells,1733);
                double dy=y-j-.13-.74*lattice(k,j,cells,3431);
                double d=dx*dx+dy*dy;
                if(d<first){
                    second=first;first=d;
                    g=lattice(k,j,cells,927);
                    slope=(lattice(k,j,cells,21)-.5)*dx+(lattice(k,j,cells,23)-.5)*dy;
                }else second=min(second,d);
            }
            double seam=smooth(.112,.001,sqrt(second)-sqrt(first));
            double chip=.27*g-.33*first+.52*slope-.19*seam;
            pixels[row*n+i]={chip,seam,.056+.86*g};
        }
    });
    std::vector<uint8_t> result(n*n*4);
    for(int y=0;y<n;y++)for(int x=0;x<n;x++){
        auto pixel=[&](int i,int j){return pixels[((j+n)%n)*n+(i+n)%n].h;};
        auto b=[](double c){return uint8_t(sat(c)*255+.5);};
        auto a=field[y*n+x];auto p=&result[4*(y*n+x)];
        p[0]=b(.5+2.6*(pixel(x-1,y)-pixel(x+1,y)));
        p[1]=b(.5+2.6*(pixel(x,y-1)-pixel(x,y+1)));
        p[2]=b(a.seam);p[3]=b(a.tone);
    }
    return result;
}
}
struct Renderer::Internal {
    id<MTLDevice> device;
    id<MTLCommandQueue> queue;
    id<MTLLibrary> library;
    Texture foliage=nil,noiseMap=nil,groundMap=nil,signMap=nil,hudMap=nil,dashMap=nil;
    Texture displayBase=nil,displayImage=nil,backup=nil,backupZ=nil;
    ui::PaintList display;
    Texture shadow[2]{},lampDepth[2]{},depth=nil,scene=nil,env=nil,envZ=nil,mirror=nil,mirrorZ=nil;
    Texture fallback=nil,blankCube=nil,floorImage=nil,floorZ=nil;
    Texture fissures=nil,aggregate=nil,chips=nil,sward=nil;
    Pass single,dual,quad,radiance,preview;
    struct Photographic {
        Texture negative=nil,paper=nil;
        id<MTLBuffer> sum=nil;
        uint64_t revision=0;
        int layers=0;
        bool printable=false;
    } photo;
    id<MTLComputePipelineState> expose=nil;
    Pipeline depthOnly,solidDepth,roadDepth,crownDepth,grassDepth,inkPipe,overlayPipe,finishPipe,glarePipe,blurPipe;
    Texture resolved=nil,glow=nil,blur=nil,spotImage=nil,spotDepth=nil;
    ScenePath path=ScenePath::Live;
    bool showApron=true,showArch=true,showPass=true,showFootings=true,showTrail=true;
    struct Lane {
        builder::Track track{};
        std::array<StaticRun,builder::count> ranges{};
        std::array<Batch,builder::count> raised;
        id<MTLBuffer> print[builder::count]{};
        std::array<std::unique_ptr<soil::Tile>,builder::count> profile;
    };
    Lane lanes[2],*visibleLane=nullptr;
    int lightMode=-1;
    double viewDistance=1.,shadowDistance=142.;
    bool allow2=false,allow4=false;
    id<MTLComputePipelineState> skinKernel=nil,normalKernel=nil,fibreKernel=nil,bondKernel=nil;
    id<MTLComputePipelineState> springKernel=nil,partKernel=nil;
    std::array<GasSpring,2> springs{};
    id<MTLComputePipelineState> fabricKernel=nil,weaveKernel=nil;
    id<MTLBuffer> pins=nil;
    Batch pattern;
    id<MTLBuffer> bindings=nil,fans=nil,corners=nil,seams=nil,fibres=nil,hems=nil;
    size_t deformCount=0;
    PlateGuide plates{};
    Texture typeMap=nil;
    std::vector<InkVertex> uiTriangles,uiBackground;
    bool inkOnCanvas=false;
    uint64_t hudRevision=0;
    id<MTLDepthStencilState> write,read,skip,shadowDepth,equal;
    dispatch_semaphore_t limit=dispatch_semaphore_create(3);
    std::array<FrameResources,3> dyn;
    std::shared_ptr<MetricsGPU> timing=std::make_shared<MetricsGPU>();
    Assets assets;
    Effects fx;
    Mesh structure,fixture,bumper;
    Stats stats;
    int idFrame=0;
    // Keep the environment of the original separate from the test.
    // After a hard stop, the two cars can be on opposite sides of the site.
    struct Reflections {
        Texture cube=nil;
        V oldPos{1e8,1e8,1e8};
        double oldTime=-100;
        bool refresh=true;
        int probeFace=0,counter=0;
        Weather conditions=Weather::Clear;
    } reflections[2];
    // CPU-only builders have disjoint output. Each launch owns its two
    // futures until they have joined, also on cancellation or shader errors.
    struct Panels {
        Bodywork car;
        Rig rig;
        Panels(const fs::path& path,ScenePrep* prep){
            car=makeCar(fs::exists(path/"Highland.pgmesh")?path:path.parent_path()/"assets");
            if(prep)prep->check();
            rig=skinRig(car);
        }
    };
    using PanelsJob=std::future<std::unique_ptr<Panels>>;
    using GroundJob=std::future<World>;
    static World makeGround(){
        World landscape;
        landscape.mesh.reserve(2460000,5350000);
        ground(landscape);
        return landscape;
    }
    // Each job owns a different slot. Never let a C++ exception cross
    // dispatch_apply. Wait for in-flight work before dropping the library
    // or returning a cancelled loader to the window.
    void makePasses(ScenePrep* prep){
        std::vector<std::function<void()>> jobs;
        auto compute=[&](id<MTLComputePipelineState> __strong& slot,NSString* name){
            jobs.emplace_back([this,&slot,name]{
                NSError *e=nil;
                auto shader=[library newFunctionWithName:name];
                if(!shader)throw std::runtime_error(std::string("Missing compute stage ")+name.UTF8String);
                slot=[device newComputePipelineStateWithFunction:shader error:&e];
                if(!slot)throw std::runtime_error(e.localizedDescription.UTF8String);
            });
        };
        auto draw=[&](Pipeline __strong& slot,NSString* v,NSString* f,int count,int blendMode=0,
                      MTLPixelFormat fmt=colorFmt,bool flat=false){
            jobs.emplace_back([this,&slot,v,f,count,blendMode,fmt,flat]{
                slot=pipeline(v,f,count,blendMode,fmt,flat);
            });
        };
        compute(skinKernel,@"deformSkin");
        compute(normalKernel,@"foldNormals");
        compute(bondKernel,@"bondPressing");
        compute(springKernel,@"fitSprings");
        compute(partKernel,@"placePanels");
        compute(fibreKernel,@"relieveStretch");
        compute(fabricKernel,@"inflateFabric");
        compute(weaveKernel,@"weaveNormals");
        compute(expose,@"integratePhoto");
        auto make=[&](Pass& p,int count,MTLPixelFormat format=colorFmt){
            draw(p.sky,@"fullScreen",@"skyPass",count,0,format);
            draw(p.road,@"groundPass",@"roadPass",count,0,format);
            draw(p.lane,@"groundPass",@"lanePass",count,0,format);
            draw(p.worked,@"trackPass",@"trackColor",count,0,format);
            draw(p.opaque,@"meshPass",@"shade",count,0,format);
            draw(p.solid,@"meshPass",@"solidColor",count,0,format);
            draw(p.rigid,@"rigidPass",@"rigidColor",count,0,format);
            draw(p.paint,@"meshPass",@"bodyColor",count,0,format);
            draw(p.ridge,@"rigidPass",@"ridgeColor",count,0,format);
            draw(p.forest,@"crownPass",@"forestColor",count,0,format);
            draw(p.leafMask,@"crownPass",@"leafMask",count,0,format);
            draw(p.blades,@"grassPass",@"solidColor",count,0,format);
            draw(p.transparent,@"meshPass",@"shade",count,1,format);
            draw(p.fall,@"fallVertex",@"fallFragment",count,1,format);
            draw(p.glint,@"glareVertex",@"glareFragment",count,1,format);
        };
        make(single,1);
        if(allow2)make(dual,2);
        if(allow4)make(quad,4);
        make(radiance,1,probeFmt);
        make(preview,allow4?4:allow2?2:1,probeFmt);
        draw(inkPipe,@"inkVertex",@"inkFragment",1,2,colorFmt,true);
        draw(overlayPipe,@"fullScreen",@"overlayPass",1,2,colorFmt,true);
        draw(finishPipe,@"fullScreen",@"sceneFinish",1,0,colorFmt,true);
        draw(glarePipe,@"fullScreen",@"glareExtract",1,0,colorFmt,true);
        draw(blurPipe,@"fullScreen",@"glareBlur",1,0,colorFmt,true);
        draw(depthOnly,@"shadowPass",@"shadowMask",1);
        draw(crownDepth,@"crownShadow",@"shadowMask",1);
        draw(grassDepth,@"grassShadow",nil,1);
        draw(solidDepth,@"solidShadow",nil,1);
        draw(roadDepth,@"roadShadow",nil,1);
        std::vector<std::exception_ptr> errors(jobs.size());
        std::atomic<bool> stop=false;
        prepareGeometry(int(jobs.size()),[&](int i)noexcept{
            if(stop.load(std::memory_order_relaxed))return;
            @autoreleasepool{
                try{
                    if(prep)prep->check();
                    jobs[i]();
                }catch(...){
                    errors[i]=std::current_exception();
                    stop.store(true,std::memory_order_relaxed);
                }
            }
        });
        for(auto& error:errors)if(error)std::rethrow_exception(error);
        if(prep)prep->check();
    }
    Internal(id<MTLDevice> d,const fs::path& shader,ScenePrep* prep):device(d){
        if(prep)prep->begin(ScenePrep::Metal);
        auto start=steady_clock::now();
        auto policy=prep?std::launch::async:std::launch::deferred;
        auto body=std::async(policy,[root=shader.parent_path(),prep]{return std::make_unique<Panels>(root,prep);});
        queue=[d newCommandQueue];
        NSError* e=nil;
        auto path=[NSString stringWithUTF8String:shader.c_str()];
        if(shader.extension()==".metallib"){
            library=[d newLibraryWithURL:[NSURL fileURLWithPath:path] error:&e];
        }else{
            NSString* src=[NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:&e];
            if(!src)throw std::runtime_error("Missing Resources/road.metal");
            auto options=[MTLCompileOptions new];
            options.languageVersion=MTLLanguageVersion3_0;
            library=[d newLibraryWithSource:src options:options error:&e];
        }
        if(!library)throw std::runtime_error(e.localizedDescription.UTF8String);
        auto state=[&](bool depthWrite,MTLCompareFunction op){
            auto desc=[MTLDepthStencilDescriptor new];desc.depthWriteEnabled=depthWrite;desc.depthCompareFunction=op;
            return [d newDepthStencilStateWithDescriptor:desc];
        };
        shadowDepth=state(true,MTLCompareFunctionLessEqual);
        write=state(true,MTLCompareFunctionGreaterEqual);
        read=state(false,MTLCompareFunctionGreaterEqual);
        equal=state(false,MTLCompareFunctionEqual);
        skip=state(false,MTLCompareFunctionAlways);
        allow2=[d supportsTextureSampleCount:2];allow4=[d supportsTextureSampleCount:4];
        // CPU geometry and texture preparation can run while Metal
        // translates the library for this GPU. The future owns the join
        // on early exit, before any pipeline slots can be destroyed.
        auto programs=std::async(policy,[this,prep]{
            @autoreleasepool{makePasses(prep);}
        });
        auto landscape=std::async(policy,makeGround);
        auto meadowJob=std::async(policy,[]{
            meadow::Field field;field.seed();return field;
        });
        for(auto& o:dyn){
            o.nodes=[device newBufferWithLength:sizeof(Source)*(maxNodes+pointLimit) options:MTLResourceStorageModeShared];
            o.imprints=[device newBufferWithLength:sizeof(Imprint)*(maxNodes+pointLimit) options:MTLResourceStorageModeShared];
        }
        blankCube=target(8,8,colorFmt,1,true);
        fallback=target(2,2,colorFmt);
        Bitmap blank(2,2);updateCanvas(blank,hudMap);updateCanvas(blank,dashMap);
        if(prep)prep->begin(ScenePrep::Materials);
        makeTextures(prep);
        if(prep)updateCanvas(prep->signs,signMap,true);
        else {Bitmap signs(boardCols*512,boardRows*128);prepareSigns(signs);updateCanvas(signs,signMap,true);}
        makeAssets(body,landscape,prep);
        {
            auto field=meadowJob.get();
            meadow::Tuft plant;
            upload(assets.grass,plant.mesh);
            assets.grassCount=plant.counts;
            assets.grassPatches=std::move(field.patches);
            assets.grassRoots=[device newBufferWithBytes:field.roots.data()
                length:field.roots.size()*sizeof(meadow::Root) options:MTLResourceStorageModeShared];
            if(!assets.grassRoots)throw std::runtime_error("Grass placement buffer allocation failed");
        }
        if(prep)prep->begin(ScenePrep::Passes);
        programs.get();
        std::cerr<<"Metal: "<<device.name.UTF8String<<", loaded scene in "<<duration<double>(steady_clock::now()-start).count()<<" s\n";
    }
    Pipeline pipeline(NSString* v,NSString* f,int count,int blendMode=0,MTLPixelFormat fmt=colorFmt,bool flat=false){
        auto p=[MTLRenderPipelineDescriptor new];
        p.vertexFunction=[library newFunctionWithName:v];
        if(!p.vertexFunction)throw std::runtime_error(std::string("Missing vertex stage ")+v.UTF8String);
        p.label=f?f:v;
        p.rasterSampleCount=count;
        if(!flat)p.depthAttachmentPixelFormat=depthFmt;
        if(f){
            p.fragmentFunction=[library newFunctionWithName:f];
            if(!p.fragmentFunction)throw std::runtime_error(std::string("Missing fragment stage ")+f.UTF8String);
            if([f isEqualToString:@"shadowMask"])p.colorAttachments[0].pixelFormat=MTLPixelFormatInvalid;
            else p.colorAttachments[0].pixelFormat=fmt;
            auto col=p.colorAttachments[0];
            if([f isEqualToString:@"leafMask"])col.writeMask=MTLColorWriteMaskNone;
            if(blendMode){
                col.blendingEnabled=YES;
                col.sourceRGBBlendFactor=blendMode==2?MTLBlendFactorOne:MTLBlendFactorSourceAlpha;
                col.destinationRGBBlendFactor=MTLBlendFactorOneMinusSourceAlpha;
                col.sourceAlphaBlendFactor=MTLBlendFactorOne;
                col.destinationAlphaBlendFactor=MTLBlendFactorOneMinusSourceAlpha;
            }
        }
        NSError* e=nil;
        auto pipe=[device newRenderPipelineStateWithDescriptor:p error:&e];
        if(!pipe)throw std::runtime_error(e.localizedDescription.UTF8String);
        return pipe;
    }
    Texture target(int w,int h,MTLPixelFormat fmt,int ms=1,bool cube=false,bool mip=false,bool writeable=false){
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:fmt width:w height:h mipmapped:mip];
        if(ms>1){desc.textureType=MTLTextureType2DMultisample;desc.sampleCount=ms;}
        if(cube)desc.textureType=MTLTextureTypeCube;
        desc.storageMode=MTLStorageModePrivate;
        desc.usage=MTLTextureUsageRenderTarget|(ms>1?MTLTextureUsageUnknown:MTLTextureUsageShaderRead);
        if(writeable)desc.usage|=MTLTextureUsageShaderWrite;
        auto result=[device newTextureWithDescriptor:desc];
        if(!result)throw std::runtime_error("Unable to allocate the selected render resolution.");
        return result;
    }
    Texture tex(int w,int h,MTLPixelFormat fmt,bool mip){
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:fmt width:w height:h mipmapped:mip];
        desc.usage=MTLTextureUsageShaderRead;desc.storageMode=MTLStorageModeShared;
        return [device newTextureWithDescriptor:desc];
    }
    void mips(Texture t){
        auto cmd=[queue commandBuffer];auto blit=[cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:t];[blit endEncoding];[cmd commit];
    }
    void updateCanvas(const Bitmap& bitmap,Texture __strong& t,bool mip=false){
        t=tex(int(bitmap.width),int(bitmap.height),colorFmt,mip);
        bitmap.upload(t);if(mip)mips(t);
    }
    void makeTextures(ScenePrep* prep){
        {
            constexpr int n=meadow::size;
            auto turf=meadow::weave();
            sward=tex(n,n,MTLPixelFormatRGBA8Unorm,true);
            [sward replaceRegion:MTLRegionMake2D(0,0,n,n) mipmapLevel:0 withBytes:turf.data() bytesPerRow:n*4];
            mips(sward);
        }
        {
            auto lines=fractureAtlas();
            constexpr int s=glassMapSize;
            fissures=tex(s,s,MTLPixelFormatRGBA8Unorm,true);
            [fissures replaceRegion:MTLRegionMake2D(0,0,s,s) mipmapLevel:0 withBytes:lines.data() bytesPerRow:s*4];
            mips(fissures);
        }
        {
            auto bytes=aggregateTile();constexpr int n=aggregateSize;
            aggregate=tex(n,n,MTLPixelFormatRGBA8Unorm,true);
            [aggregate replaceRegion:MTLRegionMake2D(0,0,n,n) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:n*4];
            mips(aggregate);
        }
        {
            auto bytes=chipTile();constexpr int n=chipSize;
            chips=tex(n,n,MTLPixelFormatRGBA8Unorm,true);
            [chips replaceRegion:MTLRegionMake2D(0,0,n,n) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:n*4];
            mips(chips);
        }
        if(prep)prep->check();
        {
            constexpr int side=woodland::atlasSize;
            std::array<Mesh,woodland::species+1> models;
            for(int i=0;i<=woodland::species;++i){
                models[i]=woodland::model(i);
                upload(assets.crowns[i],models[i]);
            }
            auto leaves=woodland::atlas(models);
            foliage=tex(side,side,MTLPixelFormatRGBA8Unorm,true);
            [foliage replaceRegion:MTLRegionMake2D(0,0,side,side) mipmapLevel:0 withBytes:leaves.data() bytesPerRow:side*4];
            mips(foliage);
        }
        constexpr int S=512;
        noiseMap=tex(S,S,MTLPixelFormatRGBA8Unorm,true);
        std::vector<uint8_t> bytes(S*S*4);
        for(int i=0;i<S*S;i++){
            double u=(i%S)/double(S),v=(i/S)/double(S);
            double f=0,amp=1,total=0;
            for(int j=4;j<=256;j*=2){
                f+=valueNoise(u,v,j,j*31)*amp;total+=amp;amp*=.63;
            }
            bytes[i*4]=uint8_t(255*noise(uint32_t(i)*16737u+3986u));
            bytes[i*4+1]=uint8_t(255*f/total);
            bytes[i*4+2]=uint8_t(valueNoise(u,v,32,71)*255);
        }
        tarLines(bytes,S);
        [noiseMap replaceRegion:MTLRegionMake2D(0,0,S,S) mipmapLevel:0 withBytes:bytes.data() bytesPerRow:S*4];
        mips(noiseMap);
        if(prep)prep->check();
        constexpr int W=4000,H=2400;
        groundMap=tex(W,H,MTLPixelFormatRG8Unorm,false);
        std::vector<uint8_t> surface(W*H*2);
        auto& world=site();auto dst=surface.data();
        dispatch_apply(H,dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0),^(size_t y){
            for(int x=0;x<W;x++)dst[2*(y*W+x)]=uint8_t(world.surface((x+.5)*.5,(y+.5)*.5));
        });
        // Red stays a nearest-sampled surface ID. Green is a separately
        // filtered soft contact mask from actual static footprints. Keep
        // elevated signs, gantries and every movable object out of it.
        for(const auto& item:world.objects){
            V c=item.center,h=item.half;
            if(c.x< -15||c.y< -15||c.x>2015||c.y>1215)continue;
            if(c.z-h.z>world.height(c.x,c.y)+.4)continue;
            const bool tree=item.kind==Solid::Trunk;
            const double radius=tree?min(4.1,h.z*.67):min(2.42,.51+h.z*.46);
            const auto m=rz(-item.yaw);
            const V extent{abs(m.a.x)*h.x+abs(m.a.y)*h.y+radius,
                           abs(m.b.x)*h.x+abs(m.b.y)*h.y+radius};
            int x0=max(0,int(2*(c.x-extent.x))),x1=min(W-1,int(2*(c.x+extent.x)));
            int y0=max(0,int(2*(c.y-extent.y))),y1=min(H-1,int(2*(c.y+extent.y)));
            for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x){
                V d=m*(V{(x+.5)*.5,(y+.5)*.5}-c);
                double l=sqrt(sq(max(0.,abs(d.x)-h.x))+sq(max(0.,abs(d.y)-h.y)));
                auto& shade=surface[2*(y*W+x)+1];
                double value=sq(sat(1.-l/radius))*(tree?.83:.79);
                shade=max(shade,uint8_t(value*255.));
            }
        }
        [groundMap replaceRegion:MTLRegionMake2D(0,0,W,H) mipmapLevel:0 withBytes:dst bytesPerRow:W*2];
    }
    void upload(Batch& b,const Mesh& mesh,bool changing=false,size_t skip=0){
        b.count=mesh.indices.size();if(!b.count)return;
        if(!changing&&!skip)b.partition(mesh);
        auto copy=[&](id<MTLBuffer> __strong& buffer,const void* ptr,size_t len){
            if(!buffer||buffer.length<len){
                buffer=[device newBufferWithLength:changing?max<size_t>(len*2,65536):len options:MTLResourceStorageModeShared];
            }
            if(!buffer)throw std::runtime_error("Metal allocation failed");
            memcpy(buffer.contents,ptr,len);
        };
        copy(b.verts,mesh.vertices.data()+skip,(mesh.vertices.size()-skip)*sizeof(Vertex));
        copy(b.indices,mesh.indices.data(),b.count*sizeof(uint32_t));
    }
    bool prepareLane(Uniforms& view,const builder::Track& track,int pane,const soil::Bed& bed,uint32_t concealed){
        auto& current=lanes[pane<0?1:0];
        visibleLane=track.enabled?&current:nullptr;
        bool changed=current.track!=track;
        if(!track.enabled){
            if(changed)current=Lane{};
            return changed;
        }
        if(track.windy()&&!assets.cabinet.count){
            Mesh body,blades;
            blowers::housing(body);blowers::impeller(blades);
            upload(assets.cabinet,body);upload(assets.impeller,blades);
        }
        static_assert(builder::count==8);
        view.lane={builder::begin,builder::center,builder::length,builder::half};
        std::array<int,builder::count> rebuild{};
        std::array<const soil::Tile*,builder::count> live{};
        int n=0;
        for(int i=0;i<builder::count;++i){
            auto& bay=track.bays[i];
            // Twenty-three exact integer bits in float. One lane fits
            // in two vector registers for all eight surface pairs.
            static_assert(int(Surface::Count)<=16&&builder::shapes<=16);
            // The zero-travel code is unused by a physical plate. Mask
            // only the paint until the loaded rear tires close its switch.
            int profile=bay.shape==builder::Shape::Rollers?
                rollers::mask(bay)+(bay.level==rollers::ballast?16:0):bay.shape==builder::Shape::Kick?
                ((concealed&(1u<<i))?0:bay.level)+builder::levels:bay.mm()+bay.layerMM();
            // The profile is geometric. Shading follows the layer that
            // receives the wheel, including cut faces in the live mesh.
            auto material=bay.cover?(bay.yields()?builder::Shape::Bed:builder::Shape::Firm):bay.shape;
            view.materials[i/4][i%4]=float(bay.left+(bay.right<<4)+(int(material)<<8)+(profile<<12));
            auto& old=current.track.bays[i];
            if(bay.yields()&&(bed.touched&(1u<<i)))live[i]=&bed.tiles[i];
            auto& prev=current.profile[i];
            if(bay.shape!=old.shape||bay.level!=old.level||bay.cover!=old.cover||
               (bay.cover&&(bay.left!=old.left||bay.right!=old.right))||bool(prev)!=bool(live[i])||
               (prev&&*prev!=*live[i]))rebuild[n++]=i;
        }
        if(n){
            struct Pending {Batch batch;id<MTLBuffer> print=nil;std::unique_ptr<soil::Tile> profile;std::exception_ptr error;};
            std::array<Pending,builder::count> pending{};
            // Publish once, after all sections have succeeded. Submitted
            // frames keep references to the original immutable buffers.
            prepareGeometry(n,[&](int k) noexcept {
                @autoreleasepool{
                    auto i=rebuild[k];
                    auto& b=pending[k].batch;
                    try{
                        if(live[i])pending[k].profile=std::make_unique<soil::Tile>(*live[i]);
                        BayMesh mesh;appendBay(mesh,track.bays[i],i,live[i]);
                        b.count=mesh.indices.size();
                        if(!b.count)return;
                        b.verts=[device newBufferWithBytes:mesh.vertices.data()
                            length:mesh.vertices.size()*sizeof(BayMesh::Point) options:MTLResourceStorageModeShared];
                        b.indices=[device newBufferWithBytes:mesh.indices.data()
                            length:b.count*sizeof(uint32_t) options:MTLResourceStorageModeShared];
                        if(live[i]){
                            auto map=impressions(*live[i]);
                            if(map.size()!=mesh.vertices.size())throw std::runtime_error("Invalid soft surface");
                            pending[k].print=[device newBufferWithBytes:map.data() length:map.size()*sizeof(Impression)
                                options:MTLResourceStorageModeShared];
                        }
                        if(!b.verts||!b.indices||(live[i]&&!pending[k].print))throw std::runtime_error("Lane allocation failed");
                    }catch(...){pending[k].error=std::current_exception();}
                }
            });
            for(auto& q:pending)if(q.error)std::rethrow_exception(q.error);
            for(int k=0;k<n;k++){
                int i=rebuild[k];
                auto& bay=track.bays[i];
                auto& b=current.raised[i]=std::move(pending[k].batch);
                current.profile[i]=std::move(pending[k].profile);
                current.print[i]=pending[k].print;
                ++stats.laneRebuilds;
                float x=float(builder::begin+(i+.5)*builder::length);
                double top=bay.top()+(live[i]?soil::maxBerm*soil::quantum:0.);
                current.ranges[i]={{x,builder::center,float(top*.5),1.f},
                    {float(.5*builder::length+.001),float(builder::half+.001),float(.5*top+.001),0.f},
                    0,uint32_t(b.count)};
            }
        }
        current.track=track;
        return changed;
    }
    void makeAssets(PanelsJob& body,GroundJob& course,ScenePrep* prep){
        if(prep)prep->begin(ScenePrep::Car);
        auto panels=body.get();
        if(prep)prep->check();
        auto& car=panels->car;
        auto& rig=panels->rig;
        deformCount=rig.bindings.size();
        const auto& cloth=restraints();
        upload(pattern,cloth.pattern);
        pins=[device newBufferWithBytes:cloth.pins.data() length:cloth.pins.size()*sizeof(ClothPin) options:MTLResourceStorageModeShared];
        plates=rig.plates;
        springs=rig.springs;
        bindings=[device newBufferWithBytes:rig.bindings.data() length:deformCount*sizeof(SkinBinding) options:MTLResourceStorageModeShared];
        fans=[device newBufferWithBytes:rig.normals.data() length:deformCount*sizeof(NormalFan) options:MTLResourceStorageModeShared];
        corners=[device newBufferWithBytes:rig.corners.data() length:rig.corners.size()*sizeof(Edges) options:MTLResourceStorageModeShared];
        seams=[device newBufferWithBytes:rig.seams.data() length:rig.seams.size()*sizeof(Seam) options:MTLResourceStorageModeShared];
        fibres=[device newBufferWithBytes:rig.fibres.data() length:rig.fibres.size()*sizeof(Fibre) options:MTLResourceStorageModeShared];
        if(!rig.hems.empty())
            hems=[device newBufferWithBytes:rig.hems.data() length:rig.hems.size()*sizeof(Hem) options:MTLResourceStorageModeShared];
        for(auto& d:dyn){
            d.skin=[device newBufferWithLength:sizeof(Joint)*deformCount options:MTLResourceStorageModePrivate];
            d.normals=[device newBufferWithLength:sizeof(F4)*deformCount options:MTLResourceStorageModePrivate];
            d.bags.verts=[device newBufferWithLength:pattern.verts.length options:MTLResourceStorageModePrivate];
            d.bags.indices=pattern.indices;
        }
        // The indices for each removable part are contiguous. Keep a
        // single draw for the intact, closed car and omit hidden hardware.
        // Neither the simulation nor its skin bindings change on peeling.
        auto split=[](Mesh& mesh,auto groupOf,std::initializer_list<size_t*> starts){
            std::vector<uint32_t> sorted;
            sorted.reserve(mesh.indices.size());
            for(size_t pass=0;pass<=starts.size();++pass){
                if(pass)*starts.begin()[pass-1]=sorted.size();
                for(size_t i=0;i<mesh.indices.size();i+=3){
                    const Vertex& v=mesh.vertices[mesh.indices[i]];
                    if(size_t(groupOf(v))!=pass)continue;
                    sorted.insert(sorted.end(),mesh.indices.begin()+i,mesh.indices.begin()+i+3);
                }
            }
            mesh.indices.swap(sorted);
        };
        split(car.shell,[](const Vertex& v){
            auto tag=v.weights&255;
            if(tag==22)return 6;
            if(tag==20)return 5;
            // The bay is omitted on an intact car. The charge door and
            // side reflectors (23) are visible even with both lids closed.
            if(tag==23)return 0;
            if(tag>=18)return 4;
            if(tag==1)return 3;
            if(tag==12)return 2;
            if(tag==2||tag==9||tag==11||tag==14||(tag==16&&v.p.x>1.45f))return 1;
            return 0;
        },{&assets.nose,&assets.tub,&assets.hood,&assets.bay,&assets.lock,&assets.struts});
        split(car.windows,[](const Vertex& v){return (v.weights&255)==9;},{&assets.lenses});
        upload(assets.shell,car.shell);upload(assets.cabin,car.cabin);upload(assets.windows,car.windows);
        for(int i=0;i<TireSet::count;++i)upload(assets.tires[i],car.tires[i]);
        upload(assets.wheel,car.wheel);upload(assets.hardware,car.hardware);upload(assets.seats,car.frontSeat);
        upload(assets.dash,car.dashboard);upload(assets.steer,car.steering);
        for(int i=0;i<2;i++){
            upload(assets.brakes[i],car.brakes[i]);
            upload(assets.discs[i],car.discs[i]);
        }
        // A larger replacement mesh simply keeps the full far shadow.
        auto fits=[](const Mesh& m,V origin,double radius){
            for(auto& v:m.vertices)if(norm2(V(v.p)-origin)>sq(radius))return false;
            return true;
        };
        constexpr V centre{1.437,0,.465};
        assets.shellFits=fits(car.shell,centre,4.)&&fits(car.cabin,centre,4.)&&
                         fits(car.frontSeat,centre,4.)&&fits(car.wheel,{},.6);
        for(auto& shape:car.tires)assets.shellFits&=fits(shape,{},.6);
        for(int i=0;i<2;i++)assets.shellFits&=fits(car.discs[i],{},.6)&&fits(car.brakes[i],{},.6);
        if(prep)prep->begin(ScenePrep::Track);
        World landscape=course.get();
        if(prep)prep->check();
        auto& surface=landscape.mesh;
        assets.groundEnd=surface.indices.size();
        // Ground has constant material and paint. Keep full precision
        // positions and normals without copying the other 24 bytes.
        struct Point {F3 p,n;};
        static_assert(sizeof(Point)==24);
        uint32_t base=uint32_t(surface.vertices.size());
        assets.groundVerts=[device newBufferWithLength:base*sizeof(Point) options:MTLResourceStorageModeShared];
        if(!assets.groundVerts)throw std::runtime_error("Terrain allocation failed");
        auto vertices=static_cast<Point*>(assets.groundVerts.contents);
        for(size_t i=0;i<base;i++){
            const auto& v=surface.vertices[i];
            if(v.kind!=float(Ground)||v.color!=0xffffffffu)throw std::runtime_error("Mixed ground materials");
            vertices[i]={v.p,v.n};
        }
        // Reserve once before the horizon, pass, trees and buildings.
        surface.reserve(3130000,12700000);
        markings(landscape);surroundings(landscape);testAreas(landscape);landscapes(landscape);
        assets.indexWorld(landscape);
        for(size_t i=assets.groundEnd;i<surface.indices.size();i++){
            if(surface.indices[i]<base)throw std::runtime_error("Mixed ground and prop indices");
            surface.indices[i]-=base;
        }
        upload(assets.world,surface,false,base);
        std::cerr<<"Ground: "<<assets.world.count/3<<" triangles / "<<assets.sectors.size()<<" sections, terrain "<<base<<" vertices, shell "<<assets.shell.count/3<<" wheel "<<assets.wheel.count/3<<"\n";
    }

    Enc begin(Command cmd,Texture color,Texture z,Texture resolve=nil,int face=0){
        auto rp=[MTLRenderPassDescriptor renderPassDescriptor];
        if(color){
            auto a=rp.colorAttachments[0];a.texture=color;
            a.loadAction=(color==floorImage||color==mirror)?MTLLoadActionClear:MTLLoadActionDontCare;
            a.clearColor=MTLClearColorMake(0,0,0,0);
            a.slice=face;
            if(resolve){a.resolveTexture=resolve;a.storeAction=MTLStoreActionMultisampleResolve;}
            else a.storeAction=MTLStoreActionStore;
        }
        auto depthAttachment=rp.depthAttachment;depthAttachment.texture=z;
        depthAttachment.loadAction=MTLLoadActionClear;
        depthAttachment.storeAction=color?MTLStoreActionDontCare:MTLStoreActionStore;
        depthAttachment.clearDepth=color?0:1;
        auto e=[cmd renderCommandEncoderWithDescriptor:rp];
        [e setCullMode:MTLCullModeNone];
        return e;
    }
    Enc composite(Command cmd,Texture dest,Pipeline pipeline,Texture src,Texture other,F4 settings,int pane=0,const Rect* box=nullptr){
        auto rp=[MTLRenderPassDescriptor renderPassDescriptor];
        auto a=rp.colorAttachments[0];a.texture=dest;
        a.loadAction=box?MTLLoadActionClear:pane>0?MTLLoadActionLoad:MTLLoadActionDontCare;
        if(box)a.clearColor=MTLClearColorMake(.039,.051,.059,1.);
        a.storeAction=MTLStoreActionStore;
        auto e=[cmd renderCommandEncoderWithDescriptor:rp];
        if(box){
            MTLViewport viewport={box->x*dest.width,box->y*dest.height,box->w*dest.width,box->h*dest.height,0.,1.};
            [e setViewport:viewport];
        }else if(pane){
            double half=double(dest.width/2);
            MTLViewport section={pane<0?0.:half,0.,pane<0?half:double(dest.width)-half,double(dest.height),0.,1.};
            [e setViewport:section];
        }
        [e setRenderPipelineState:pipeline];
        [e setFragmentTexture:src atIndex:0];[e setFragmentTexture:other atIndex:1];
        [e setFragmentBytes:&settings length:sizeof(settings) atIndex:0];
        [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        if(pane>0||box){
            MTLViewport full={0.,0.,double(dest.width),double(dest.height),0.,1.};
            [e setViewport:full];
        }
        return e;
    }
    Enc presentScene(Command cmd,Texture output,const Video& v,bool studio,int pane){
        if(v.bloom){
            int w=max(2,int(resolved.width)/4),h=max(2,int(resolved.height)/4);
            if(!glow||int(glow.width)!=w||int(glow.height)!=h){
                glow=target(w,h,colorFmt);blur=target(w,h,colorFmt);
            }
            auto extract=composite(cmd,glow,glarePipe,resolved,nil,F4{1.f/resolved.width,1.f/resolved.height,0,0});
            extract.label=@"Extract bright reflections";[extract endEncoding];
            auto horizontal=composite(cmd,blur,blurPipe,glow,nil,F4{1.f/w,0,0,0});
            horizontal.label=@"Horizontal glow";[horizontal endEncoding];
            auto vertical=composite(cmd,glow,blurPipe,blur,nil,F4{0,1.f/h,0,0});
            vertical.label=@"Vertical glow";[vertical endEncoding];
        }
        float strength=std::array{0.f,.111f,.214f,.36f}[v.bloom]*(studio?.63f:1.f);
        F4 grade={v.sharpness*.01f,v.vignette*.088f,strength,float(v.quality.scale)*.01f};
        auto display=composite(cmd,output,finishPipe,resolved,v.bloom?glow:resolved,grade,pane);
        display.label=@"Lens, scaling and full-resolution HUD";
        return display;
    }
    void precipitation(Enc e,const Uniforms& u,Pass& pass){
        int sky=int(u.weather.x);
        if(sky<1||sky>3)return;
        // A world-space volume for this eye. Dirtying only the pipeline and
        // depth state keeps the other textures available to the glass pass.
        int n=std::array{5400,9300,15000,21600}[int(u.motion.w)];
        if(sky==1)n=n*2/5;
        if(sky==3)n=n*3/4;
        if(u.eye.w==2||u.settings.z>=5.)n/=2;
        [e setRenderPipelineState:pass.fall];
        [e setDepthStencilState:read];
        [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:n];
        ++stats.draws;stats.triangles+=2*n;stats.precipitation+=n;
    }
    void bind(Enc e,const Uniforms& u,FrameResources& f){
        [e setVertexBytes:&u length:sizeof(u) atIndex:1];
        [e setVertexBuffer:f.skin offset:0 atIndex:3];
        [e setVertexBuffer:f.normals offset:0 atIndex:4];
        [e setFragmentTexture:foliage atIndex:8];
        [e setDepthStencilState:write];
    }
    void sky(Enc e,const Uniforms& u,FrameResources& f,Pass& pass,bool geometryOnly=false){
        [e setRenderPipelineState:pass.sky];
        for(int i=0;i<2;i++){
            Texture beam=u.beamScale.x>0?lampDepth[i]:shadow[0];
            [e setFragmentTexture:beam atIndex:14+i];
            [e setVertexTexture:beam atIndex:i];
        }
        [e setFragmentBytes:&u length:sizeof(u) atIndex:1];
        [e setFragmentTexture:noiseMap atIndex:0];
        [e setFragmentTexture:(!geometryOnly&&(u.car.w>.5||u.plane.w>.5))?floorImage:fallback atIndex:9];
        [e setDepthStencilState:skip];
        if(!geometryOnly)[e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [e setRenderPipelineState:pass.opaque];
        bind(e,u,f);
        [e setFragmentTexture:groundMap atIndex:1];
        [e setFragmentTexture:shadow[0] atIndex:2];[e setFragmentTexture:shadow[1] atIndex:3];
        [e setFragmentTexture:signMap atIndex:4];
        [e setFragmentTexture:u.eye.w==1?blankCube:env atIndex:5];
        [e setFragmentTexture:u.eye.w==2?fallback:mirror atIndex:6];
        [e setFragmentTexture:dashMap atIndex:7];
        [e setFragmentTexture:fissures atIndex:10];
        [e setFragmentTexture:aggregate atIndex:11];
        [e setFragmentTexture:chips atIndex:12];
        [e setFragmentTexture:sward atIndex:13];
    }
    void draw(Enc e,const Batch& b,const PerMesh& o,size_t first=0,size_t count=0){
        if(!b.count)return;
        if(!count)count=b.count;
        [e setVertexBuffer:b.verts offset:0 atIndex:0];
        [e setVertexBytes:&o length:sizeof(o) atIndex:2];
        [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:count indexType:MTLIndexTypeUInt32 indexBuffer:b.indices indexBufferOffset:first*sizeof(uint32_t)];
        stats.triangles+=count/3;stats.draws++;
    }
    // Each model is uploaded once. Copy only visible tree placements to
    // Metal, in groups comfortably under the 4 KiB inline buffer limit.
    // Same placements for the main camera, shadows, mirrors and probes.
    void drawTrees(Enc e,const Pass* pass,int shadowPass,const ClipSides& planes,V eye,Pipeline restore,bool mask=false){
        struct Plant {F4 at,spin,dye;};
        struct Group {Plant data[80];int count=0;};
        static_assert(sizeof(Group)<=4096);
        std::array<Group,woodland::species+1> bins;
        bool active=false;
        auto flush=[&](int variety){
            auto& bin=bins[variety];
            if(!bin.count)return;
            if(!active){
                Pipeline pipeline=crownDepth;
                if(pass)pipeline=mask?pass->leafMask:path==ScenePath::DirectTrees?pass->singlePassTrees:pass->forest;
                [e setRenderPipelineState:pipeline];
                active=true;
            }
            auto& b=assets.crowns[variety];
            [e setVertexBuffer:b.verts offset:0 atIndex:0];
            [e setVertexBytes:bin.data length:sizeof(Plant)*bin.count atIndex:6];
            [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:b.count
               indexType:MTLIndexTypeUInt32 indexBuffer:b.indices indexBufferOffset:0 instanceCount:bin.count];
            stats.triangles+=bin.count*b.count/3;stats.draws++;bin.count=0;
        };
        auto& forest=assets.forest;
        double reach=shadowPass==3?142.:shadowPass?(shadowPass==1?59.:1.89*shadowDistance):1030.*viewDistance;
        const double inner=51.*viewDistance,outer=85.*viewDistance;
        for(auto& stand:forest.stands){
            if(norm2(stand.center-eye)>sq(reach+norm(stand.extent)))continue;
            if(planes.outside({vec(stand.center,1.),vec(stand.extent),0,0}))continue;
            for(auto i=stand.first;i<stand.end;++i){
                auto& plant=forest.plants[i];
                auto h=plant.height;
                auto center=plant.at+Z*(h*.51);
                auto dd=norm2(center-eye);
                if(dd>sq(reach+h))continue;
                double r=woodland::halfSpan*h*plant.width;
                if(planes.outside({vec(center,1.),vec({r,r,.55*h+.85}),0,0}))continue;
                auto emit=[&](int variety,float cover){
                    auto& bin=bins[variety];
                    bin.data[bin.count++]={vec(plant.at,h),{plant.cosine,plant.sine,plant.width,plant.radius},
                         {float(plant.form),plant.brightness,cover,plant.cosine*6.28f}};
                    if(bin.count==80)flush(variety);
                };
                if(dd>=sq(outer)){emit(woodland::distant,-1.f);continue;}
                float near=dd<=sq(inner)?1.f:float(smooth(outer,inner,sqrt(dd)));
                if(near>.001f)emit(plant.form,near);
                if(near<.999f)emit(woodland::distant,near-1.f);
            }
        }
        for(int i=0;i<=woodland::species;++i)flush(i);
        if(active){
            [e setRenderPipelineState:restore];
            [e setVertexBuffer:assets.world.verts offset:0 atIndex:0];
        }
    }
    void drawMeadow(Enc e,const Uniforms& u,const Pass* pass,int shadowPass,const ClipSides& planes,V eye,Pipeline restore){
        if(shadowPass>1||u.eye.w!=0||!assets.grassRoots)return;
        // The small shadow map follows the car and covers the only
        // region where a blade is large enough to give a stable shadow.
        bool active=false;
        double scale=viewDistance,reach=shadowPass?13.:meadow::limits[0]*scale;
        auto& b=assets.grass;
        for(auto& patch:assets.grassPatches){
            if(!showPass&&patch.center.y>1200.)continue;
            if(!showTrail&&patch.branch)continue;
            double d=norm2(patch.center-eye);
            if(d>sq(reach+patch.radius))continue;
            if(planes.outside({vec(patch.center,1.),vec(patch.extent),0,0}))continue;
            if(!active){
                [e setRenderPipelineState:pass?pass->blades:grassDepth];
                [e setVertexBuffer:b.verts offset:0 atIndex:0];
                active=true;
            }
            int tier=d<=sq(meadow::limits[2]*scale+patch.radius)?2:
                     d<=sq(meadow::limits[1]*scale+patch.radius)?1:0;
            uint32_t count=assets.grassCount[tier];
            [e setVertexBuffer:assets.grassRoots offset:patch.first*sizeof(meadow::Root) atIndex:6];
            [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:count indexType:MTLIndexTypeUInt32
               indexBuffer:b.indices indexBufferOffset:0 instanceCount:patch.count];
            stats.triangles+=patch.count*(count/3);stats.draws++;
        }
        if(active){
            [e setRenderPipelineState:restore];
            [e setVertexBuffer:assets.world.verts offset:0 atIndex:0];
        }
    }
    void world(Enc e,const Uniforms& u,const State& state,const Pass* pass,int shadowPass=0){
        auto& markers=state.markers;
        const auto& bank=state.bridges;
        auto& b=assets.world;if(!b.count)return;
        PerMesh o;
        [e setVertexBuffer:(path>=ScenePath::Packed?assets.groundVerts:assets.referenceVerts) offset:0 atIndex:0];
        [e setVertexBytes:&o length:sizeof(o) atIndex:2];
        V eye{u.eye.x,u.eye.y,u.eye.z};
        V f=unit({u.forward.x,u.forward.y,u.forward.z});
        double cosf=1./sqrt(1.+simd_length_squared(u.right)+simd_length_squared(u.up)),sinf=sqrt(1-cosf*cosf);
        uint32_t first=0,cnt=0;
        auto flush=[&]{
            if(!cnt)return;
            [e drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:cnt indexType:MTLIndexTypeUInt32 indexBuffer:b.indices indexBufferOffset:first*4];
            stats.triangles+=cnt/3;stats.draws++;cnt=0;
        };
        ClipSides planes(u,shadowPass!=0);
        bool split=path>=ScenePath::Opaque&&pass;
        bool specialized=path>=ScenePath::Live;
        bool terrain=assets.groundEnd>0;
        Pipeline restore=pass?pass->opaque:depthOnly,active=restore;
        auto select=[&](Pipeline p){
            if(active==p)return;
            flush();
            [e setRenderPipelineState:p];active=p;
        };
        // Multi-material coverage is only needed on the custom lane.
        // Leave the common ground and the rest of the world on the
        // single-material pipeline, including the mountain pass.
        if(terrain){
            if(path>=ScenePath::Packed)[e setRenderPipelineState:(pass?(visibleLane?pass->lane:pass->road):roadDepth)];
            else if(pass&&visibleLane)[e setRenderPipelineState:pass->referenceLane];
        }
        for(auto& c:assets.sectors){
            if(terrain&&c.index>=assets.groundEnd){
                flush();
                [e setVertexBuffer:b.verts offset:0 atIndex:0];
                [e setRenderPipelineState:restore];
                terrain=false;
            }
            bool works=c.group>=worksLines&&c.group<worksDeck+tilt::count;
            bool bundle=c.group>=tireStackGroup&&c.group<tireStackGroup+bundles::count;
            if(bundle&&(state.bundles.live&(1u<<(c.group-tireStackGroup))))continue;
            if((c.group==farm::former&&showFootings)||
               ((c.group==farm::foot||c.group==farm::detail||c.group==farm::signFoot)&&!showFootings))continue;
            if(works&&(!showArch||bank.closed))continue;
            if(c.revision&&(c.revision>0)!=showTrail)continue;
            if((c.group==oldGate&&showPass)||(c.group==passFittings&&!showPass))continue;
            if(!showArch&&c.group>=archGroup&&c.group<=archDetail)continue;
            if(!showApron&&(c.group==apronGroup||c.group>=markerGroup+int(site().apronFirst)))continue;
            if(c.group>=postGroup){
                if(!showPass||state.posts.displaced(c.group-postGroup))continue;
            }else if(c.group>=markerGroup&&markers.count&&markers.displaced(c.group-markerGroup))continue;
            V d=c.center-eye;
            double radius=c.radius;
            if(c.group==passRoad||c.group==passDistant){
                if(shadowPass&&eye.y+shadowDistance<1120.)continue;
                bool close=norm2(d)<=sq((u.eye.w==1?94.:198.)*viewDistance+radius);
                if(close!=(c.group==passRoad))continue;
            }
            if(shadowPass){
                if(c.group==1||c.group==2||c.group==4||c.group==worksLines||c.group==apronGroup||c.group==archLines||c.group==archDetail)continue;
                double reach=shadowPass==3?142.:shadowPass==1?59.:1.89*shadowDistance;
                if(norm2(d)>sq(reach+radius))continue;
            }else{
                double z=dot(d,f),dd=norm2(d);
                if(c.group==archDetail&&(u.eye.w!=0||dd>sq(265*viewDistance+radius)))continue;
                if(c.group==farm::detail&&dd>sq(168*viewDistance+radius))continue;
                if(c.group==1 && dd>sq((u.eye.w==1?305:516)*viewDistance+radius))continue;
                if((c.group==3||c.group==passFittings||c.group==farm::signFoot||bundle)&&dd>sq((u.eye.w==1?410:790)*viewDistance+radius))continue;
                if((c.group==6||c.group>=markerGroup)&&dd>sq(max(213.,300*viewDistance)+radius))continue;
                if(z< -radius)continue;
                double r=radius+max(0.,z)*sinf;
                if((dd-z*z)*cosf*cosf>r*r)continue;
            }
            if(c.group>=farm::heads&&c.group<farm::foot){
                // Local blade vertices live at the origin. Cull by the
                // enclosing world sphere, then pose the whole assembly.
                bool rotor=c.group>=farm::rotors;
                auto& t=site().turbines[c.group-(rotor?farm::rotors:farm::heads)];
                auto pose=farm::motion(t,{u.weather.z,u.weather.w,0.},state.clock);
                flush();select(restore);
                PerMesh hub;
                hub.transform=matrix(rotor?pose.blades:pose.head);
                draw(e,b,hub,c.index,c.count);
                [e setVertexBytes:&o length:sizeof(o) atIndex:2];
                continue;
            }
            if(works&&c.group>=worksDeck){
                flush();
                select(restore);
                PerMesh beam;
                beam.transform=matrix(bank.pose(c.group-worksDeck));
                draw(e,b,beam,c.index,c.count);
                [e setVertexBytes:&o length:sizeof(o) atIndex:2];
                continue;
            }
            for(auto i=c.begin;i<c.end;i++){
                const auto& run=assets.ranges[i];
                if(path!=ScenePath::Full&&planes.outside(run))continue;
                if(split&&!terrain)
                    select(specialized&&run.ridge?pass->ridge:run.masked?restore:pass->rigid);
                if(first+cnt!=run.first){flush();first=run.first;}
                cnt+=run.count;
            }
        }
        flush();
        if(terrain)[e setRenderPipelineState:restore];
        select(restore);
        // A trunk can hide thousands of cutout fragments. Write only
        // coverage first, then light the winning samples. Neither pass
        // changes the instance order, projection, wind or depth bias.
        bool twoPass=pass&&path!=ScenePath::DirectTrees;
        if(twoPass){
            drawTrees(e,pass,shadowPass,planes,eye,restore,true);
            [e setDepthStencilState:equal];
        }
        drawTrees(e,pass,shadowPass,planes,eye,restore);
        if(twoPass)[e setDepthStencilState:write];
        drawMeadow(e,u,pass,shadowPass,planes,eye,restore);
        if(visibleLane){
            [e setRenderPipelineState:pass?pass->lane:roadDepth];
            for(int i=0;i<builder::count;i++){
                auto& part=visibleLane->ranges[i];
                if(!part.count||(path!=ScenePath::Full&&planes.outside(part)))continue;
                bool worked=pass&&visibleLane->print[i]!=nil;
                if(worked){
                    [e setRenderPipelineState:pass->worked];
                    [e setVertexBuffer:visibleLane->print[i] offset:0 atIndex:5];
                }
                draw(e,visibleLane->raised[i],o);
                if(worked)[e setRenderPipelineState:pass->lane];
            }
            [e setRenderPipelineState:restore];
            if(visibleLane->track.windy()){
                PerMesh bank,rotor;
                for(int i=0;i<builder::count;++i){
                    int level=visibleLane->track.bays[i].air();
                    if(!level)continue;
                    Pose body=blowers::placement(i,level);
                    if(path!=ScenePath::Full&&planes.outside({vec(body.p,1.),vec(gust::dimensions*.5),0,0}))continue;
                    bank.transform=matrix(body);
                    draw(e,assets.cabinet,bank);
                    for(int k=0;k<4;++k){
                        rotor.transform=matrix(blowers::rotor(body,k,level,state.clock));
                        draw(e,assets.impeller,rotor);
                    }
                }
                [e setVertexBytes:&o length:sizeof(o) atIndex:2];
            }
        }
    }
    // Draw and road shading share exactly the same interpolated wheel pose.
    static Pose assemblyPose(const State& a,const PoseSample& pose,int i,bool ghost,bool clean){
        const auto& w=a.wheels[i];
        if(clean)return {pose.pose*w.datum(i),pose.pose.r};
        Pose assembly=pose.pose*Pose{hub0(i)+Z*pose.travel[i],rz(pose.angle[i])*rx(-side(i)*pose.camber[i])};
        if(!ghost){
            if(w.detached)return {w.freePos,ortho(w.freeFront,w.freeAxis)};
            auto geo=geometry(w,i,a.rack.travel);
            assembly.p=pose.pose*(geo.point+Z*(pose.travel[i]-(w.q-w.kit.lift())));
        }
        return assembly;
    }
    void vehicle(Enc e,const Game& g,const Frame& frame,FrameResources& dyn,const Pass* pass,bool windows,bool ghost=false){
        bool shadowPass=!pass;
        const auto& c=g.shown();const auto& a=c.state;
        auto pose=ghost?*g.reference():frame.interpolated.value_or(sample(c));
        bool inside=!ghost&&!shadowPass&&(frame.camera.view==1||frame.camera.view==2);
        PerMesh body;body.transform=matrix(pose.pose);
        body.params={(deform(a)||frame.exploded)&&!frame.undamaged?1.f:0.f,0.f,ghost?1.f:0.f,1.f};
        double opacity=1;
        if(ghost){
            if(!g.studying())opacity=smooth(.04,1.30,gap(pose.pose.p,frame.interpolated->pose.p));
            if(opacity<.008)return;
            if(auto prior=g.mountainGhost()){
                opacity*=rivalOpacity(frame.camera,frame.interpolated->pose,pose.pose);
                if(opacity<.008)return;
                body.params.z=prior->lamps?3.f:2.f;
            }
            body.params.x=0;body.params.w=opacity;
        }
        if(windows){
            auto sky=c.spec.road.weather;
            bool coated=!frame.garage&&(sky==Weather::Rain||sky==Weather::Downpour||sky==Weather::Snow);
            if(!frame.xray&&(!inside||coated||(!ghost&&!frame.undamaged&&a.shell.impactFrame.hit())))
                draw(e,assets.windows,body,0,frame.strip>=3?assets.lenses:assets.windows.count);
            return;
        }
        Coverage coverage{path>=ScenePath::Opaque&&!ghost?pass:nullptr};
        auto object=[&](const Batch& b,const PerMesh& o,size_t first=0,size_t count=0){
            if(!b.count)return;
            if(!coverage.pass||(o.params.x>0&&dyn.cutouts)||b.sections.empty()){
                coverage.select(e,false);
                draw(e,b,o,first,count);
                return;
            }
            const auto finish=count?first+count:b.count;
            for(auto& part:b.sections){
                if(part.end<=first)continue;
                auto end=std::min(finish,part.end);
                const bool fixed=o.params.x==0.f&&o.params.y==0.f&&o.params.z==0.f&&o.params.w==1.f&&o.tire.z==0.f;
                coverage.select(e,!part.masked,fixed,path>=ScenePath::Live&&part.body);
                draw(e,b,o,first,end-first);
                if(end==finish)break;
                first=end;
            }
        };
        if(!frame.xray){
            if(!ghost&&(frame.bonnet>0||frame.service||frame.strip)){
                object(assets.shell,body,0,frame.strip>=3?assets.nose:frame.service?assets.tub:assets.hood);
                if(!frame.strip){
                    auto lid=body;lid.transform=matrix(pose.pose*bonnetPose(frame.bonnet));
                    object(assets.shell,lid,assets.hood,assets.bay-assets.hood);
                }
                object(assets.shell,body,assets.bay,(frame.strip>=5?assets.lock:assets.struts)-assets.bay);
            }else object(assets.shell,body,0,body.params.x>0?assets.shell.count:assets.bay);
        }
        if(!ghost){
            if(dyn.fixture.count)object(dyn.fixture,{});
            if(dyn.structure.count){
                PerMesh chassis;chassis.transform=body.transform;
                object(dyn.structure,chassis);
            }
            if(!frame.xray){
                object(assets.cabin,body);
                if(!inside)object(assets.seats,body);
                if(!shadowPass)object(assets.dash,body);
                auto wheel=body;wheel.params.x=0;
                wheel.transform=matrix(pose.pose*Pose{wheelPivot,ry(wheelTilt)*rx(-a.rack.travel*spec::handLock/spec::rackLimit)});
                if(!shadowPass)object(assets.steer,wheel);
                if(!frame.undamaged&&dyn.bags.count){
                    PerMesh restraint;restraint.transform=body.transform;
                    for(int i=0;i<7;++i)if(dyn.cloth.age[i].x>0.f){
                        auto& part=restraints().pieces[i];
                        object(dyn.bags,restraint,part.index,part.indices);
                    }
                }
            }
            if(!frame.garage)object(dyn.parts,{});
        }
        for(int i=0;i<4;i++){
            if(frame.standWheel>=0&&frame.standWheel!=i)continue;
            const auto& w=a.wheels[i];int s=side(i);
            PerMesh o;
            Pose assembly=assemblyPose(a,pose,i,ghost,frame.undamaged);
            M mirror=s>0?M{}:M{X,-Y,Z};
            o.transform=matrix(assembly*Pose{{},mirror});
            if(!ghost&&(!w.detached||frame.undamaged))object(assets.brakes[i/2],o);
            Pose spin=assembly*Pose{{},ry(pose.spin[i])*mirror};
            o.transform=matrix(spin);o.params.y=1;o.params.z=ghost?1:0;o.params.w=opacity;
            o.plane=vec(spin.r.inv(w.normal),w.detached?spec::radius:max(.225,w.rad-w.compression));
            // Deformation from inflation and runout affects the whole
            // casing. The tread itself recedes only above the groove floors.
            auto& t=w.tire;
            o.tire={float(w.compression),float((w.rad+c.spec.load.lostRubber())/spec::radius-1),
                    float(w.brake.rotor),float(t.dirt)};
            o.rubber={float(t.band[0].depth),float(t.band[1].depth),float(t.band[2].depth),
                      w.material==Surface::Snow?-1.f:float(t.water)};
            if(!frame.undamaged&&!ghost){
                if(w.form.stroke>0.)o.rimDent=vec(mirror*w.form.axis,w.form.stroke/(spec::radius-WheelForm::root));
                if(w.form.face>0.)o.fixture=vec(spin.r.inv(-w.form.normal),w.form.face);
            }
            if(!frame.undamaged&&!ghost&&!w.detached&&a.shell.impactFrame.pinch[i]>.0001){
                o.pinch=vec(spin.r.inv(pose.pose.r.a)*(front(i)?1.:-1.),float(w.rad-a.shell.impactFrame.pinch[i]));
            }
            if(frame.undamaged){o.tire={.018,0,20,0};o.rubber={.0071f,.0071f,.0071f,0};o.plane=vec(spin.r.inv(pose.pose.r.c),spec::radius-.018);}
            if(!ghost)object(assets.discs[i/2],o);
            if(frame.standWheel<0||frame.standTire){
                int set=w.compound<Compound::Count?int(w.compound):0;
                o.params.y=float(1+set);
                if(frame.thermogram&&!ghost&&!frame.undamaged)
                    o.thermogram={float(t.band[0].skin),float(t.band[1].skin),float(t.band[2].skin),2.f};
                if(frame.flatView&&!ghost&&!frame.undamaged)
                    o.thermogram={float(i),0.f,0.f,3.f};
                object(assets.tires[set],o);
                o.thermogram={};
                o.params.y=1.f;
                object(assets.wheel,o);
            }
        }
        coverage.select(e,false);
    }
    bool deform(const State& a)const{
        return a.shell.impactFrame.moving||a.shell.impactFrame.hit()||a.shell.crushWork>0||a.shell.frictionWork>0||a.shell.contact>0;
    }
    // Headlamp output belongs to the assembly. Disconnected wiring
    // and cracks affect illumination even if no body skin was displaced.
    // These planes project vehicle coordinates into each lamp's frame.
    // Make each shadow frustum follow the actual lamp assembly,
    // including bent brackets. Use the same three projector rows for
    // shadow depth and light falloff in the material shader.
    void lampShadows(Command cmd,Uniforms& view,FrameResources& dyn,const State& car,
                     V center,M body,int resolution){
        constexpr double near=.17,far=148.;
        constexpr double factor=far/(far-near);
        view.beamLens={1.04f,.52f,.235f,float(near)};
        view.beamScale={1.f/resolution,2.f/resolution,float(factor),view.beamScale.w};
        for(int i=0;i<2;++i){
            auto& depth=lampDepth[i];
            if(!depth||int(depth.width)!=resolution)depth=target(resolution,resolution/2,depthFmt);
            auto enc=begin(cmd,nil,depth);
            enc.label=i?@"Right headlamp":@"Left headlamp";
            if(view.outage[i]<.9999f){
                Uniforms s=view;
                auto row=view.projector+3*i;
                auto axis=[&](int j){return body*V{row[j].x,row[j].y,row[j].z};};
                V f=axis(0),l=axis(1),u=axis(2);
                V at=center-f*row[0].w-l*row[1].w-u*row[2].w;
                V x=-l/view.beamLens.x,y=(u+f*view.beamLens.z)/view.beamLens.y;
                s.eye=vec(at);s.forward=vec(f);
                s.clip=simd_transpose(F44{vec(x,-dot(x,at)),vec(y,-dot(y,at)),
                                          vec(f*factor,-(near+dot(f,at))*factor),vec(f,-dot(f,at))});
                [enc setRenderPipelineState:depthOnly];
                [enc setDepthBias:.000002 slopeScale:1.55 clamp:.006];
                bind(enc,s,dyn);[enc setDepthStencilState:shadowDepth];
                world(enc,s,car,nullptr,3);
                draw(enc,dyn.targets,{});draw(enc,dyn.parts,{});
            }
            [enc endEncoding];
        }
    }
    void lamps(const State& a,Uniforms& view,const Frame& frame){
        auto& hit=a.shell.impactFrame;
        if(!frame.undamaged){
            view.lamps={float(hit.lamps[0]),float(hit.lamps[1]),float(hit.tailLamps[0]),float(hit.tailLamps[1])};
            for(int i=0;i<4;i++){
                double cut=hit.mounts[i].disconnected;
                view.outage[i]=cut?float(smooth(0.,.019,a.clock-cut)):0.f;
            }
        }
        for(int i=0;i<2;++i){
            double hand=i==0?1.:-1.;
            Pose carrier{};
            auto id=i==0?Panel::LeftLight:Panel::RightLight;
            if(!frame.undamaged&&hit.moves(id))
                carrier=hit.parts[int(id)].relative(frame.interpolated->pose);
            double bend=frame.undamaged?0.:hit.mounts[i].angle;
            M tilt=rz(hand*bend*.68)*ry(bend*.58);
            V pivot{3.037,hand*.685,.666};
            V offset{.215,0.,0.};
            auto at=carrier*(pivot+tilt*offset-offset)-V{1.437,0.,.465};
            auto axes=carrier.r*tilt;
            for(int j=0;j<3;j++)view.projector[3*i+j]=vec(axes[j],-dot(at,axes[j]));
        }
    }
    void updateSkin(Command cmd,FrameResources& f,const Car& car,Uniforms& view,const Frame& frame){
        const auto& a=car.state;
        // The panel kernel only produces negative coverage from an
        // invisible patch or a liner fastener on that patch. A dent by
        // itself does not require the fragment shader to discard pixels.
        f.cutouts=false;
        lamps(a,view,frame);
        if((!deform(a)&&!frame.exploded)||frame.undamaged)return;
        auto nodes=static_cast<Source*>(f.nodes.contents);
        const auto& hit=a.shell.impactFrame;
        Buckle params{};
        Dies dies;
        dies.road=&car.spec.road;dies.bed=&a.soil;
        std::array<PanelTransform,panelCount> assembly{};
        Pose carPose=frame.interpolated->pose;
        if(hit.moving||frame.exploded)for(int j=1;j<panelCount;j++){
            auto& out=assembly[j];
            if(hit.moves(Panel(j))){
                const auto& p=hit.parts[j];
                out.pose=matrix(p.relative(carPose));
                V at=p.pose.p;
                V normal=a.soil.normal(car.spec.road,at);
                at.z=a.soil.height(car.spec.road,at);
                out.plane=vec(carPose.r.inv(normal),dot(normal,carPose.p-at));
                out.motion={float(smooth(0.,.042,a.clock-p.moving)),1.f,0.f,0.f};
            }else if(frame.exploded)out.pose=matrix(frame.offsets[j]);
        }
        for(int i=0;i<17;i++){
            auto& m=hit.hood[i];
            params.hood[i]={float(m.shortening),float(m.rise),float(m.peak),0};
        }
        for(int i=0;i<15;i++){
            V p=beamCentroid(frameDef(),hit,i,true);
            params.beam[i]=vec(p,frameDef().patch[frameDef().frontBumpers[0].first+i].at.x-p.x);
        }
        params.front={float(hit.clips[0]),float(hit.clips[1]),float(hit.lamps[0]),float(hit.lamps[1])};
        params.back={float(hit.deckClips[0]),float(hit.deckClips[1]),float(hit.mirrors[0]),float(hit.mirrors[1])};
        params.mode={float(hit.hit()),float(hit.stroke),float(a.clock-hit.contactTime),0};
        // The beam solver carries the contact load. Keep the much finer
        // render triangles between neighbouring samples on the same side
        // of a rigid tool, including after the player hides the tool.
        if(onSite(car.spec.road)&&(hit.hit()||hit.moving)){
            const auto& pose=frame.interpolated->pose;
            dies.body=pose;dies.crush=a.shell.barrierCrush;
            V mid=pose*V{1.38,0.,.75};
            int count=0;
            auto addTool=[&](int id,V point,double radius){
                if(count==int(std::size(params.dies)))return;
                auto& obj=site().objects[id];
                if(!obj.deployed(car.spec.road.track))return;
                for(int i=0;i<count;++i)if(dies.tools[i]==&obj)return;
                M frame=obj.rotation();
                V center=obj.center,size=obj.half;
                if(obj.kind==Solid::Foam){
                    center+=frame.a*(.5*a.shell.barrierCrush);
                    size.x-=.5*a.shell.barrierCrush;
                }
                V t=frame.inv(point-center);
                if(abs(t.x)>size.x+radius||abs(t.y)>size.y+radius||abs(t.z)>size.z+radius)return;
                M basis=pose.r.transpose()*frame;
                V direct=unit(frame.inv(mid-center).flat(),-X);
                dies.tools[count]=&obj;
                auto& tool=params.dies[count++];
                tool={vec(pose.local(center),float(obj.id)),vec(basis.a,direct.x),vec(basis.b,direct.y),
                      vec(basis.c,center.z<=size.z+.001?1.f:0.f),
                      vec(size,obj.round()?2.f:float(obj.edge()))};
                if(obj.edge())for(int i=1;i<Flat150::count;++i){
                    V u=Flat150::vertices[i]-Flat150::origin;
                    V v=Flat150::vertices[(i+1)%Flat150::count]-Flat150::origin;
                    V n=unit(-left(v-u));
                    params.flats[i-1]=vec(n,dot(u,n));
                }
            };
            for(int id:site().nearby(mid.x,mid.y))addTool(id,mid,3.06);
            if(hit.moving)for(auto& part:hit.parts)if(part.moving)
                for(int id:site().nearby(part.pose.p.x,part.pose.p.y))addTool(id,part.pose.p,part.radius+.11);
            params.mode.w=float(count);
        }
        for(int i:{0,1})if(auto& h=hit.housings[i];h.released){
            const auto& body=frame.interpolated->pose;
            M r=body.r.transpose()*h.frame.r;
            params.housings[i]=matrix({body.local(h.frame.p)-r*housingCentre(i),r});
        }
        if(hit.hit()){
            auto tilt=bendPlates(plates,hit,params.plates,dies);
            if(!bumper.vertices.empty())conformBeam(bumper,dies,params.plates,tilt[0]);
            params.plateTilt={float(tilt[0]),float(tilt[1]),0.f,0.f};
            // An arch liner is attached around the opening. The centre of
            // its well can be much closer to the motor than the fender and
            // must not inherit the motor's displacement through proximity.
            static const auto fasteners=[]{
                struct Clip {std::vector<std::pair<int,double>> points;};
                std::array<std::array<Clip,9>,4> anchors;
                auto& d=frameDef();
                for(int wheel=0;wheel<4;++wheel)for(int j=0;j<=8;++j){
                    double a=j*pi/8.;
                    V p{(front(wheel)?spec::base:0.)+(front(wheel)?1:-1)*.405*cos(a),side(wheel)*.898,.337+.405*sin(a)};
                    auto& row=anchors[wheel][j].points;
                    double sum=0.;
                    for(int i=0;i<d.outer;++i){
                        auto& g=d.patch[i];
                        if(g.zone==Zone::Lamp||g.zone==Zone::TailLamp||glazing(g.zone))continue;
                        double m=norm2(p-g.at);
                        if(m>.038)continue;
                        double w=std::exp(-m/.0073);
                        row.push_back({i,w});sum+=w;
                    }
                    for(auto& c:row)c.second/=sum;
                }
                return anchors;
            }();
            for(int j=0;j<4;++j)for(int k=0;k<9;++k){
                V shift{};double cut=0.;
                for(auto [i,w]:fasteners[j][k].points){
                    shift+=pg::travel(hit,i)*w;
                    cut+=w*float(!hit.visible(i));
                }
                params.arches[j][k]=vec(shift,cut);
            }
            // The lower edge and waist of the actual nose at each station.
            // Keep the splash shield and grille behind the loaded face even
            // when the bumper slips past its original undertray mounts.
            auto& d=frameDef();
            for(int i=0;i<d.outer;i++){
                auto& g=d.patch[i];V p=g.at;
                if(g.zone!=Zone::Nose||p.x<3.31||abs(p.y)>.826)continue;
                int j=clamp(int(11.5+p.y/.075),0,22);
                auto& profile=params.frontEdge[j];
                if(abs(abs(p.y)-.600)<.007&&(abs(p.z-.205)<.022||abs(p.z-.498)<.022)){
                    int row=2*int(p.y<0)+int(p.z>.35);
                    params.returns[row]=vec(pg::travel(hit,i),p.x);
                }
                if(abs(p.z-.205)<.022&&p.x>profile.x){
                    profile.x=p.x;profile.y=pg::travel(hit,int(i)).x;
                }
                if(abs(p.z-.498)<.022&&p.x>profile.z){
                    profile.z=p.x;profile.w=pg::travel(hit,int(i)).x;
                }
            }
        }
        for(int i=0;i<4;i++){
            auto& w=a.wheels[i];
            params.tires[i]=vec(geometry(w,i,a.rack.travel).point,w.detached?0.f:float(w.rad));
            params.axles[i]=vec(rz(w.angle)*rx(-side(i)*w.camber)*Y*side(i),float(hit.pinch[i]));
        }
        for(int j=0;j<7;j++){
            auto& p=hit.panes[j];view.panes[j]=vec(p.start,p.intensity);
            view.ages[j/4][j%4]=float(max(0.,a.clock-p.time));
        }
        view.crash={float(hit.hit()),float(frame.damageView),float(frame.heatRange),float(a.clock)};
        for(int i=0;i<4;i++){
            auto& m=hit.mounts[i];
            params.modules[i]={float(m.angle),m.loss,float(m.distortion),view.lamps[i]};
        }
        if(hit.hit()){
            const auto& d=frameDef();
            auto tool=static_cast<Imprint*>(f.imprints.contents);
            for(size_t i=0;i<d.patch.size();i++){
                const auto& p=hit.point[i];
                // Doubled angles avoid cancelling two strokes along the same
                // scratch in opposite directions. The pole imprint belongs
                // to the damaged patch even after a later, unrelated hit.
                double angle=p.streak*(2.*pi/256.);
                float drag=p.scrape/255.f;
                V shift=pg::travel(hit,int(i));
                float post=0.f;
                double line=0.;
                if(i<size_t(d.outer)&&hit.impressions[i].stroke&&hit.visible(int(i))){
                    // Reconstruct the instantaneous cylinder in the moving
                    // panel's frame. On unloading its centre moves with
                    // the substrate. Only plastic deformation retains it.
                    const auto& mark=hit.impressions[i];const auto& g=d.patch[i];
                    V n=mark.normal(),axis=mark.axis();
                    V center=g.center+shift-n*(site().objects[2].half.x+g.radius);
                    post=float(smooth(.003,.051,norm(p.permanent))*smooth(.004,.042,.0001*mark.stroke)
                             *smooth(250.,3250.,p.peakLoad));
                    line=g.at.x>-.42&&g.at.x<3.12?center.x:center.y;
                    tool[i+maxNodes]={vec(center*post,post),vec(axis*post),vec(n*post)};
                }
                if(!hit.visible(i))f.cutouts=true;
                nodes[i+maxNodes]={vec(shift,drag),
                    {p.pressure/255.f,p.tear/255.f,float(!hit.visible(i)),p.contact/255.f},
                    {drag*float(cos(angle)),drag*float(sin(angle)),float(line*post),post}};
            }
        }
        params.plateTilt.z=float(hit.moving);
        auto encoder=[cmd computeCommandEncoder];encoder.label=@"Panel deformation";
        [encoder setComputePipelineState:skinKernel];
        [encoder setBuffer:bindings offset:0 atIndex:0];[encoder setBuffer:f.nodes offset:0 atIndex:1];
        [encoder setBuffer:f.skin offset:0 atIndex:2];[encoder setBytes:&params length:sizeof(params) atIndex:3];
        [encoder setBuffer:f.imprints offset:0 atIndex:4];
        [encoder setBytes:assembly.data() length:sizeof(assembly) atIndex:7];
        [encoder dispatchThreads:MTLSizeMake(deformCount,1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
        if(hit.peakDisplacement>.018){
            [encoder setComputePipelineState:fibreKernel];
            [encoder setBuffer:f.skin offset:0 atIndex:1];[encoder setBuffer:f.normals offset:0 atIndex:2];
            [encoder setBuffer:seams offset:0 atIndex:3];[encoder setBuffer:fibres offset:0 atIndex:4];
            [encoder setBytes:&params length:sizeof(params) atIndex:6];
            uint32_t passes=hit.peakDisplacement>.29?6:2;
            for(uint32_t k=0;k<passes;k++){
                uint32_t phase=(k+1==passes&&params.mode.w>0.)?k|256:k;
                [encoder setBytes:&phase length:sizeof(phase) atIndex:5];
                [encoder dispatchThreads:MTLSizeMake(deformCount,1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
            }
        }
        [encoder setComputePipelineState:normalKernel];
        [encoder setBuffer:f.skin offset:0 atIndex:1];[encoder setBuffer:fans offset:0 atIndex:2];
        [encoder setBuffer:corners offset:0 atIndex:3];[encoder setBuffer:f.normals offset:0 atIndex:4];
        [encoder dispatchThreads:MTLSizeMake(deformCount,1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
        if(hems&&hit.hit()){
            [encoder setComputePipelineState:bondKernel];
            [encoder setBuffer:hems offset:0 atIndex:3];
            [encoder setBytes:&params length:sizeof(params) atIndex:5];
            [encoder dispatchThreads:MTLSizeMake(hems.length/sizeof(Hem),1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
            [encoder setComputePipelineState:springKernel];
            [encoder setBytes:springs.data() length:sizeof(springs) atIndex:3];
            [encoder dispatchThreads:MTLSizeMake(max(springs[0].count,springs[1].count),2,1) threadsPerThreadgroup:MTLSizeMake(64,1,1)];
        }
        if(frame.exploded||hit.moving){
            [encoder setComputePipelineState:partKernel];
            [encoder setBuffer:bindings offset:0 atIndex:0];[encoder setBuffer:f.skin offset:0 atIndex:1];
            [encoder setBuffer:f.normals offset:0 atIndex:2];
            [encoder setBytes:&params length:sizeof(params) atIndex:5];
            [encoder dispatchThreads:MTLSizeMake(deformCount,1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
            if(hems&&hit.parts[int(Panel::Hood)].pinned){
                // While hinged, only the upper eye travels with the hood.
                [encoder setComputePipelineState:springKernel];
                [encoder setBuffer:fans offset:0 atIndex:2];
                [encoder setBytes:springs.data() length:sizeof(springs) atIndex:3];
                [encoder setBuffer:f.normals offset:0 atIndex:4];
                [encoder dispatchThreads:MTLSizeMake(max(springs[0].count,springs[1].count),2,1) threadsPerThreadgroup:MTLSizeMake(64,1,1)];
            }
        }
        [encoder endEncoding];
    }
    void inflate(Command cmd,FrameResources& dyn,const State& car,const Frame& frame){
        dyn.bags.count=0;
        if(frame.undamaged||frame.xray||!car.shell.impactFrame.airbags)return;
        dyn.cloth=drape(car);
        for(auto& q:dyn.cloth.age)if(q.x>0.f)dyn.bags.count=pattern.count;
        if(!dyn.bags.count)return;
        auto encoder=[cmd computeCommandEncoder];encoder.label=@"Restraint fabric";
        [encoder setComputePipelineState:fabricKernel];
        [encoder setBuffer:pins offset:0 atIndex:0];
        [encoder setBuffer:pattern.verts offset:0 atIndex:1];
        [encoder setBuffer:dyn.bags.verts offset:0 atIndex:2];
        [encoder setBytes:&dyn.cloth length:sizeof(ClothMotion) atIndex:3];
        MTLSize size=MTLSizeMake(restraints().pins.size(),1,1);
        [encoder dispatchThreads:size threadsPerThreadgroup:MTLSizeMake(128,1,1)];
        [encoder setComputePipelineState:weaveKernel];
        [encoder dispatchThreads:size threadsPerThreadgroup:MTLSizeMake(128,1,1)];
        [encoder endEncoding];
    }
    void updateDisplay(Command cmd,const Game& g,const Frame& frame,FrameResources& slot){
        int page=frame.cabinPage;
        if(page<0||!display.ready||!typeMap)return;
        // The dashboard and the views that sample it share the same command
        // buffer. Each live pane gets its own vertex storage until completion.
        // Paint the static map once, then add a small dynamic instrument pass.
        display.begin(600,370);
        try{instrumentLayer(g,page,frame.directions?&*frame.directions:nullptr,frame.reverseView,frame.mountainNotes);}
        catch(...){ui::stream=nullptr;throw;}
        ui::stream=nullptr;
        auto& data=display.triangles;
        size_t bytes=data.size()*sizeof(InkVertex);
        if(!slot.instruments||slot.instruments.length<bytes)
            slot.instruments=[device newBufferWithLength:std::max(size_t(65536),2*bytes) options:MTLResourceStorageModeShared];
        if(!slot.instruments)throw std::runtime_error("Unable to allocate instrument data");
        if(bytes)memcpy(slot.instruments.contents,data.data(),bytes);
        auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
        auto color=pass.colorAttachments[0];
        color.texture=displayImage;
        color.loadAction=MTLLoadActionClear;color.storeAction=MTLStoreActionStore;
        auto e=[cmd renderCommandEncoderWithDescriptor:pass];
        e.label=@"Cockpit display";
        [e setRenderPipelineState:overlayPipe];[e setFragmentTexture:displayBase atIndex:0];
        [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        if(bytes){
            [e setRenderPipelineState:inkPipe];[e setVertexBuffer:slot.instruments offset:0 atIndex:0];
            [e setFragmentTexture:typeMap atIndex:0];
            [e setFragmentTexture:frame.reverseView&&backup?backup:fallback atIndex:1];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:data.size()];
        }
        [e endEncoding];
        auto blit=[cmd blitCommandEncoder];
        [blit generateMipmapsForTexture:displayImage];[blit endEncoding];
        dashMap=displayImage;
    }
    // The full-size graded print lives in its own texture. The live preview
    // and saved PNG see the same pixels. Guides and UI are added only after
    // scaling into the window. A settled view needs no further 3D passes.
    void projectPrint(const Frame& frame,Texture output,Command cmd,FrameResources& dyn){
        auto present=composite(cmd,output,overlayPipe,photo.paper,nil,F4{},0,&frame.still->box);
        present.label=@"Photo preview";
        overlay(present,frame,dyn);
    }
    void exposePrint(const ExposurePass& pass,Command cmd,float scale,const Video& v){
        int w=pass.width,h=pass.height;
        const auto count=photo.layers;
        auto integrate=[cmd computeCommandEncoder];integrate.label=@"Accumulate linear light";
        [integrate setComputePipelineState:expose];
        [integrate setTexture:photo.negative atIndex:0];[integrate setTexture:resolved atIndex:1];
        [integrate setBuffer:photo.sum offset:0 atIndex:0];
        F4 info={float(count),1.f/(count+1),pass.chroma,scale};
        [integrate setBytes:&info length:sizeof(info) atIndex:1];
        [integrate dispatchThreads:MTLSizeMake(w,h,1) threadsPerThreadgroup:MTLSizeMake(16,8,1)];
        [integrate endEncoding];
        auto grade=presentScene(cmd,photo.paper,v,false,0);
        grade.label=@"Develop photo";[grade endEncoding];
        ++photo.layers;
        photo.printable=pass.save&&photo.layers==pass.samples;
    }
    void releasePrint(){
        if(!photo.negative)return;
        photo={};resolved=depth=scene=nil;
        for(auto& cache:reflections)cache.refresh=true;
    }
    void encodeScene(const Game& driver,const Frame& frame,Texture output,Command cmd,int pane){
        const Game& g=frame.preview?*frame.preview:driver;
        auto& dyn=this->dyn[idFrame++%3];
        if(frame.still){
            const auto& pass=*frame.still;
            int w=pass.width,h=pass.height;
            if(w<=0||h<=0||w>4096||h>4096||pass.index<0||pass.samples<1||pane)
                throw std::runtime_error("Invalid photo exposure");
            if(!photo.negative||photo.negative.width!=size_t(w)||photo.negative.height!=size_t(h)){
                releasePrint();
                photo.negative=target(w,h,probeFmt);
                photo.paper=target(w,h,colorFmt);
                photo.sum=[device newBufferWithLength:size_t(w)*h*3*sizeof(float) options:MTLResourceStorageModePrivate];
                if(!photo.sum){releasePrint();throw std::runtime_error("Photo too large");}
                resolved=target(w,h,colorFmt,1,false,false,true);
                depth=target(w,h,depthFmt);scene=nil;
            }
            if(photo.revision!=pass.revision){
                photo.revision=pass.revision;photo.layers=0;photo.printable=false;
                reflections[0].refresh=true;
            }
            if(photo.layers>pass.index||photo.layers>=pass.samples){
                stats.width=w;stats.height=h;stats.msaa=1;
                stats.displayW=int(output.width);stats.displayH=int(output.height);
                projectPrint(frame,output,cmd,dyn);
                return;
            }
        }else releasePrint();
        if(!frame.reverseView)updateDisplay(cmd,g,frame,dyn);
        auto& [cube,oldPos,oldTime,refresh,probeFace,counter,conditions]=reflections[pane<0?1:0];
        const auto& car=g.shown();const auto& a=car.state;
        Frame current=frame;
        if(!current.interpolated)current.interpolated=sample(car);
        auto& pose=*current.interpolated;
        auto joints=static_cast<Source*>(dyn.nodes.contents);
        for(int i=0;i<maxNodes;i++){
            const auto& n=a.shell.node[i];
            joints[i]={vec(n.set+n.elastic,n.scuff),vec(n.scratch,n.fracture),{}};
        }
        movingParts(g,fx,frame.camera.position,false);
        if(frame.garage){fx.particles.clear();fx.marks.clear();}
        if(!frame.arrows.empty()){
            // Draw into the depth-tested marks layer. These guides are
            // overlays on the road, not physical objects or saved tracks.
            auto& m=fx.marks;
            double prior=m.alpha;
            for(const auto& hint:frame.arrows){
                using pg::gold::Pedal;
                V q=hint.center;
                double away=norm((q-frame.camera.position).flat());
                if(away>112.)continue;
                double width=.50+smooth(7.,58.,away)*.33;
                double half=.84+smooth(9.,65.,away)*.35;
                RGB color=hint.foot==Pedal::Power?0x2defc8:hint.foot==Pedal::Coast?0xf9fcff:0xff5414;
                auto dir=hint.forward;
                V left=unit(cross(Z,dir));
                m.alpha=.84*smooth(110.,68.,away);
                uint32_t last=0;
                for(int j=0;j<=4;++j){
                    double s=j*.5-1.;
                    uint32_t k=0;
                    for(int i=0;i<2;++i){
                        V at=q+dir*(s*half)+left*((2*i-1)*width);
                        at.z=elevation(car.spec.road,at)+.045;
                        uint32_t index=m.vertex(at,Z,{color,DrivingTip},2*i-1,s);
                        if(!i)k=index;
                    }
                    if(j)m.quad(last,k,k+1,last+1);
                    last=k;
                }
            }
            m.alpha=prior;
        }
        testFixture(fixture,current.barrier,a,car.spec.road);
        if(frame.rigging){
            // Low anchors and tensioners on the rolling road. The four
            // inboard ends follow the exact attachment points in the solve.
            auto& m=fixture;
            for(int i=0;i<4;i++){
                V a=frame.rigging->anchor[i],end=frame.rigging->tie[i];
                M axes=ortho(end-a,cross(Z,end-a));
                V side=axes.b,along=axes.a,up=axes.c;
                m.bevel(a-Z*.048,{.38,.29,.066},.012,charcoal,{},2);
                for(double l:{-.14,.14})for(double k:{-.096,.096}){
                    V p=a+V{l,k,-.022};
                    m.cylinder(p,p+Z*.019,.021,silver,6);
                }
                m.ring(a,side,.056,.013,chrome,16,6);
                V start=a+along*.049;
                double length=norm(end-start);
                constexpr Paint orange{0xff6617,Matte};
                m.box((start+end)*.5,{length,.063,.009},orange,axes);
                for(double k:{-.024,.024})
                    m.box((start+end)*.5+up*.005+side*k,{length,.002,.0016},0x95230d,axes);
                m.box(start+along*.063+up*.008,{.13,.061,.006},0xffaf29,axes);
                V ratchet=a+along*.36;
                for(double k:{-.041,.041})
                    m.box(ratchet+side*k+up*.017,{.185,.009,.058},steel,axes);
                for(double k:{-.063,.056}){
                    V axle=ratchet+along*k+up*.014;
                    m.cylinder(axle-side*.052,axle+side*.052,.021,silver,10);
                }
                m.box(ratchet+up*.051-along*.028,{.19,.079,.014},silver,axes);
                m.box(ratchet+up*.054-along*.11,{.071,.088,.024},rubber,axes);
            }
        }
        if(!frame.undamaged&&!frame.damageView&&!frame.xray)
            fragments(car,fixture,fx.particles,frame.camera.position,frame.paint);
        upload(dyn.fixture,fixture,true);
        if(frame.standWheel>=0)suspensionModel(a,structure,frame.standWheel);
        else if(frame.undamaged&&frame.service){
            auto clean=std::make_unique<State>();
            configureUnits(clean->shell.impactFrame,car.spec.load);
            structureModel(*clean,structure,0,0,true,frame.strip,pose.pose);
        }else if(frame.undamaged||(!frame.xray&&frame.damageView>0))structure.clear();
        else structureModel(a,structure,frame.damageView,frame.bonnet,frame.service,frame.strip,
                            pose.pose,frame.exploded?&frame.offsets:nullptr);
        bumper.clear();
        if(!frame.damageView&&!frame.xray&&frame.strip<5&&
           (frame.service||frame.exploded||(!frame.undamaged&&a.shell.impactFrame.hit()))){
            static const ImpactFrame clear{};
            const auto& damage=frame.undamaged?clear:a.shell.impactFrame;
            frontAssembly(damage,bumper,frame.strip<4);
            if(frame.exploded||damage.moves(Panel::Tail)||damage.moves(Panel::Deck)||
               (damage.hit()&&damage.first.x<.55))rearAssembly(damage,bumper);
        }
        upload(dyn.targets,fx.targets,true);
        upload(dyn.parts,fx.hardware,true);upload(dyn.marks,fx.marks,true);upload(dyn.particles,fx.particles,true);
        const auto& v=frame.video;
        auto [width,height]=v.sceneSize(int(output.width)/(pane?2:1),int(output.height));
        int samples=v.quality.aa==2&&allow4?4:v.quality.aa&&allow2?2:1;
        if(frame.still){
            width=frame.still->width;height=frame.still->height;
            // Keep the finder clean while adjusting. Once stationary,
            // each subpixel exposure replaces hardware multisampling.
            samples=frame.still->samples>1?1:allow4?4:allow2?2:1;
        }
        auto& normal=frame.still?(samples==1?radiance:preview):samples==4?quad:samples==2?dual:single;
        if(!depth||int(depth.width)!=width||int(depth.height)!=height||int(depth.sampleCount)!=samples){
            depth=target(width,height,depthFmt,samples);
            scene=samples==1?nil:target(width,height,frame.still?probeFmt:colorFmt,samples);
            if(!frame.still)resolved=target(width,height,colorFmt);
        }
        int cascade=v.shadowSize(),envSize=v.envSize(),mirrorW=v.mirrorSize(),mirrorH=int(mirrorW*.301);
        shadowDistance=v.shadowRange();
        if(!shadow[0]||int(shadow[0].width)!=cascade)
            for(auto& t:shadow)t=target(cascade,cascade,depthFmt);
        if(!cube||int(cube.width)!=envSize){
            cube=target(envSize,envSize,probeFmt,1,true,true);
            refresh=true;
        }
        env=cube;
        if(!envZ||int(envZ.width)!=envSize)envZ=target(envSize,envSize,depthFmt);
        if(!mirror||int(mirror.width)!=mirrorW){
            mirror=target(mirrorW,2*mirrorH,colorFmt);mirrorZ=target(mirrorW,2*mirrorH,depthFmt);
        }
        if(lightMode!=v.light||viewDistance!=v.sceneFactor()){
            lightMode=v.light;viewDistance=v.sceneFactor();
            for(auto& cache:reflections)cache.refresh=true;
        }
        stats.width+=width;stats.height=height;stats.msaa=samples;
        stats.displayW=int(output.width);stats.displayH=int(output.height);
        stats.shadow=cascade;stats.reflection=envSize;stats.mirror=mirrorW;
        V light=unit(std::array<V,5>{V{-.47,.71,.69},V{.83,.48,.201},V{-.23,.41,.83},V{-.89,.33,.15},V{1.,.185,.173}}[v.light]);
        V center=pose.pose*V{1.437,0,.465};
        Uniforms common{};
        auto& pass=alpine::pass();
        common.passLimits={float(alpine::lowLine),float(pass.topLine()),float(pass.length()),float(alpine::gate)};
        common.filmInfo.y=2.f/height;
        common.shadow=sunMatrix(center,light,6.65,129.,cascade);
        common.farShadow=sunMatrix(center,light,shadowDistance,690.,cascade);
        common.sun=vec(light,frame.sun?1:0);
        common.paint=rgb(frame.paint);
        common.inspectionLight=vec(frame.camera.target,frame.inspectionLight);
        auto& road=car.spec.road;
        if(prepareLane(common,frame.garage?builder::Track{}:road.track,pane,a.soil,
                       frame.concealPlates?~a.shuttles.used:0u))refresh=true;
        static_assert(int(builder::Shape::Kick)==14&&builder::levels==10&&
                      kick::entry==13.22&&kick::exit==15.78&&kick::width==3.74);
        static_assert(int(builder::Shape::Rollers)==15&&rollers::inset==.14&&rollers::halfLength==6.&&
                      rollers::inner==.16&&rollers::outer==1.42);
        // Keep the 3 m repeating reference marks stable after a long
        // coast and in independently scrubbed comparison views.
        if(!frame.garage&&a.drums.used)for(int i=0;i<rollers::positions;++i)
            common.beltTravel[i/4][i%4]=float(std::remainder(a.drums.rotors[i].travel,3.));
        if(!frame.garage&&a.shuttles.active)for(int i=0;i<builder::count;++i)
            common.plateTravel[i/4][i%4]=float(a.shuttles.read(road.track,i,a.clock).offset);
        auto skyState=frame.garage?Weather::Clear:road.weather;
        // The film is read at the shown physics tick, including when a
        // replay is paused or running backwards. A comparison may render
        // different tracks on its two sides.
        if(!frame.undamaged&&!frame.damageView&&!frame.xray&&!g.studying()&&!g.lab&&
           !g.run.trails().empty()){
            auto residue=roadFilm(g.run.trails(),a,road.weather);
            for(int i=0;i<panelCount;i++)for(int k=0;k<4;k++){
                const auto& d=residue[i][k];
                common.film[i*4+k]={float(d.mud),float(d.dust),float(d.snow),float(d.water)};
                common.filmInfo.x=std::max(common.filmInfo.x,float(d.amount()+d.water));
            }
        }
        // Use the time of the solved state even if the viewer is paused,
        // moving backwards, or watching a second simulated car.
        common.weather={float(skyState),float(a.clock),float(road.wind.x),float(road.wind.y)};
        common.motion=vec(a.v,v.quality.scenery);
        if(skyState!=Weather::Clear){
            auto blade=weather::wipers(skyState,a.clock);
            common.blades={float(blade.elapsed),float(blade.duration),float(blade.period),float(blade.position())};
        }
        showApron=apronOpen(road);showArch=archOpen(road);
        showPass=passOpen(road.layout);
        showFootings=road.layout>=Fixture::PostFixed;
        showTrail=hasTrail(road.layout);
        if(showTrail){
            auto& stage=timber::road();
            int j=0;
            for(auto& zone:stage.sections())if(zone.terrain!=Surface::Gravel&&j<int(std::size(common.trailZones)))
                common.trailZones[j++]={float(zone.start),float(zone.end),float(zone.terrain),0.f};
            common.trailLimits={float(timber::lead),float(stage.finish()),float(stage.length()),float(j)};
        }
        if(!frame.garage)assets.forest.read(terrainFor(road));
        if(!showPass)common.passLimits.w=0.f;
        bool flush=curbFree(road);
        common.curbs={float(leftCurb(road)/curbStock),flush?0.f:1.f,float(adjustable(road)||flush),float(showArch)};
        auto flash=frame.undamaged?0u:a.lighting.flash(a.clock);
        common.lights={float(a.stopLamps()),
                       float(a.inputs.gear<0),float(flash>>8),float(frame.lamps&&!a.lighting.dark())};
        common.beamScale.w=float(frame.lamps&&a.lighting.high());
        common.car=vec(center,frame.garage?1:0);common.carX=vec(pose.pose.r.a);common.carY=vec(pose.pose.r.b);
        if(!frame.garage&&v.light>=3){
            // The test strip has one regular row. Give the shader the
            // actual lens position and pitch of its fixtures.
            static const F4 line=[](){
                V a{},b{};int n=0;
                for(auto& post:site().structures)if(post.type==Furnishing::Lighting){
                    b=post.p+paving::floodCenter;
                    if(!n++)a=b;
                }
                return n==18?vec(a,(b.x-a.x)/(n-1)):F4{};
            }();
            common.flood=line;
        }
        if(frame.garage){
            M basis=frame.stage?rz(angle(pose.pose.r.a)):pose.pose.r;
            auto origin=frame.stage?V{center.x,center.y,frame.stage->p.z}:center-basis.c*.465;
            if(!frame.undamaged)floorContact(common,a,origin,basis);
            common.shadow=sunMatrix(center,basis*unit({.695,.321,.643}),3.05,6.35,cascade);
            common.farShadow=sunMatrix(center,basis*unit({-.386,-.618,.721}),3.05,6.35,cascade);
            common.carX.w=float(frame.bonnet);
        }
        if(frame.stage){
            // The test floor is tied to the ground. Keep its datum fixed
            // when the car rotates, pitches or rides up onto the fixture.
            auto& stage=*frame.stage;
            auto level=rz(angle(pose.pose.r.a));
            common.car.z=float(stage.p.z+.465);common.car.w=2;
            common.carX=vec(level.a);common.carY=vec(level.b);
            V delta=center-stage.p;
            common.stage={float(delta.x),float(delta.y),float(stage.r.a.x),float(stage.r.a.y)};
            common.silhouette[0]=vec(pose.pose*V{1.384,0,.68});
            common.silhouette[1]=vec(pose.pose.r.a);
            common.silhouette[2]=vec(pose.pose.r.b);
        }
        if(!frame.undamaged&&!frame.damageView&&!frame.xray){
            auto& lid=a.shell.impactFrame.parts[int(Panel::Deck)];
            double raised=lid.free?1.:lid.angle;
            if(frame.exploded){
                auto& pose=frame.offsets[int(Panel::Deck)];
                raised=norm(pose*V{-.857,0,.68}-V{-.857,0,.68});
            }
            common.carY.w=float(smooth(.03,.44,raised));
        }
        common.atmosphere={float(v.light),1.f/cascade,float(shadowDistance),float(viewDistance)};
        bool rearView=frame.mirror&&!frame.garage&&(frame.camera.view==1||frame.camera.view==2);
        auto glasses=rearView?rear::mirrors(frame.camera,double(width)/height,pose.pose,a):rear::Glasses{};
        int glassMask=0;
        for(int i=0;i<3;i++)if(glasses[i].on)glassMask|=1<<i;
        stats.mirrorMask|=glassMask;
        common.settings={float(frame.exposure*v.exposure()),float(frame.now),float(frame.camera.view),float(glassMask)};
        updateSkin(cmd,dyn,car,common,current);
        if(!bumper.vertices.empty())structure.append(bumper);
        upload(dyn.structure,structure,true);
        inflate(cmd,dyn,a,current);
        // The two orthographic passes have the same light-space axes.
        // Every point within 6.33 m uses only the inner map. Leave more
        // than a metre for normal bias, centre snapping and the PCF taps
        // (the widest far texel at any preset is under 0.15 m).
        bool nearOnly=path!=ScenePath::Full&&!frame.garage&&assets.shellFits&&
                      !frame.exploded&&!deform(a)&&!frame.bonnet&&!dyn.bags.count&&
                      !dyn.structure.count&&!dyn.fixture.count;
        if(!frame.garage&&!frame.hideCar){
            common.contact={path==ScenePath::NoContact?0.f:1.f,0,0,0};
            for(int i=0;i<4;i++){
                auto& w=a.wheels[i];
                auto hub=assemblyPose(a,pose,i,false,frame.undamaged);
                common.tireCenter[i]=vec(hub.p,frame.undamaged?spec::radius:w.rad);
                common.tireAxle[i]=vec(hub.r.b,spec::section*.5);
                if(frame.flatView&&!frame.undamaged)for(int k=0;k<Tire::sectors;++k)
                    common.wear[k][i]=uint16_t(clamp(w.tire.flats[k]*1.e6+.5,0.,65535.));
                if(w.detached||norm2(hub.p-center)>9.){
                    common.contact.y=1;
                    nearOnly=false;
                }
            }
        }
        for(int j=0;j<2;j++){
            auto e=begin(cmd,nil,shadow[j]);e.label=@"Directional shadow";
            Uniforms s=common;
            s.clip=j?s.farShadow:s.shadow;s.eye=vec(center);
            [e setRenderPipelineState:depthOnly];[e setDepthBias:.000016 slopeScale:1.04 clamp:.004];
            bind(e,s,dyn);[e setDepthStencilState:shadowDepth];
            if(!frame.garage){world(e,s,a,nullptr,j+1);draw(e,dyn.targets,{});}
            // Keep the full vertex deformation even on dented panels.
            // Wheels still use the full deformation, including tread wear.
            if(path!=ScenePath::Full&&!dyn.cutouts)
                [e setRenderPipelineState:solidDepth];
            if(!frame.hideCar){
                // Moving markers and the deformable yard target share
                // this batch with the links and can be any distance away.
                if(j&&nearOnly)draw(e,dyn.parts,{});
                else vehicle(e,g,current,dyn,nullptr,false);
            }
            [e endEncoding];
        }
        if(!frame.garage&&v.light>=3&&common.lights.w>.001)
            lampShadows(cmd,common,dyn,a,center,pose.pose.r,std::array{448,704,1152,1664}[v.quality.shadows]);
        V probeCenter=center+Z*.56;
        if(!frame.garage){
            V n=a.soil.normal(car.spec.road,center,.31);
            common.ground=vec(n,(center.z-a.soil.height(car.spec.road,center))*n.z);
        }
        bool all=refresh||conditions!=skyState||norm2(center-oldPos)>sq(19.)||
                 (frame.still&&norm2(center-oldPos)>sq(.025));
        int interval=std::array{4,2,1,1}[v.quality.reflections];
        int frameNumber=counter++;
        bool probeTick=all||(frameNumber%interval==0&&(norm2(center-oldPos)>sq(.04)||frame.now-oldTime>.23));
        if(probeTick&&!frame.garage){
            int count=all?6:v.quality.reflections==3?2:1;
            stats.faces+=count;
            for(int i=0;i<count;i++){
                int face=all?i:probeFace;
                probeFace=(face+1)%6;
                auto u=envView(common,probeCenter,face);
                auto e=begin(cmd,env,envZ,nil,face);
                e.label=@"Paint reflections";
                sky(e,u,dyn,radiance);world(e,u,a,&radiance);draw(e,dyn.targets,{});
                [e endEncoding];
            }
            auto blit=[cmd blitCommandEncoder];[blit generateMipmapsForTexture:env];[blit endEncoding];
            oldPos=center;oldTime=frame.now;conditions=skyState;refresh=false;
        }
        // Use the car itself to complete the rolling environment map.
        // On slopes or the high track a level water plane is not valid.
        bool poolReflection=skyState!=Weather::Clear&&skyState!=Weather::Snow&&!frame.hideCar&&
            v.quality.reflections>=2&&frame.camera.view!=1&&frame.camera.view!=2&&
            center.z<3.6&&abs(a.soil.height(road,center))<.018&&common.ground.z>.998&&
            frame.camera.position.z>.04&&norm2(frame.camera.position-center)<sq(32.);
        if(frame.garage||poolReflection){
            const int w=std::max(64,width/2),h=std::max(36,height/2);
            if(!floorImage||int(floorImage.width)!=w||int(floorImage.height)!=h){
                floorImage=target(w,h,colorFmt,1,false,true);floorZ=target(w,h,depthFmt);
            }
            Camera flipped=frame.camera;
            auto normal=poolReflection||frame.stage?Z:pose.pose.r.c;
            auto origin=poolReflection?V{}:frame.stage?frame.stage->p:pose.pose.p;
            auto reflect=[&](V d){return d-2*normal*dot(d,normal);};
            flipped.position=origin+reflect(flipped.position-origin);
            flipped.target=origin+reflect(flipped.target-origin);
            flipped.up=-reflect(flipped.up);
            flipped.raise=-flipped.raise;
            auto view=projection(common,flipped,double(width)/height,3);
            view.filmInfo.y=2.f/floorImage.height;
            auto e=begin(cmd,floorImage,floorZ);e.label=poolReflection?@"Standing water":@"Studio floor";
            sky(e,view,dyn,single,true);
            if(!frame.hideCar)vehicle(e,g,current,dyn,&single,false);
            [e setRenderPipelineState:single.transparent];[e setDepthStencilState:read];
            if(!frame.hideCar)vehicle(e,g,current,dyn,&single,true);
            [e endEncoding];
            auto blur=[cmd blitCommandEncoder];[blur generateMipmapsForTexture:floorImage];[blur endEncoding];
        }
        if(glassMask){
            // One render pass. The cabin glass spans the top of the atlas
            // and each door has an independent bottom half. Scissor as
            // well as viewport so a triangle cannot leak into a neighbor.
            auto e=begin(cmd,mirror,mirrorZ);e.label=@"Cabin and door mirrors";
            for(int i=0;i<3;i++){
                if(!glasses[i].on)continue;
                int w=i?mirrorW/2:mirrorW,x=i==2?w:0,y=i?mirrorH:0;
                MTLViewport port={double(x),double(y),double(w),double(mirrorH),0.,1.};
                MTLScissorRect scissor={NSUInteger(x),NSUInteger(y),NSUInteger(w),NSUInteger(mirrorH)};
                [e setViewport:port];[e setScissorRect:scissor];
                auto u=projection(common,glasses[i].lens,double(w)/mirrorH,2);
                u.filmInfo.y=2.f/mirrorH;
                sky(e,u,dyn,single);
                world(e,u,a,&single);draw(e,dyn.targets,{});
                if(i){
                    PerMesh body;body.transform=matrix(pose.pose);
                    body.params={deform(a)&&!frame.undamaged?1.f:0.f,0.f,0.f,1.f};
                    draw(e,assets.shell,body,0,body.params.x>0?assets.shell.count:assets.bay);
                }
                draw(e,dyn.parts,{});
                [e setRenderPipelineState:single.transparent];[e setDepthStencilState:read];
                draw(e,dyn.marks,{});
                if(u.weather.x>0.)precipitation(e,u,single);
            }
            [e endEncoding];
        }
        if(frame.reverseView){
            if(!rear::unavailable(a)){
                // One feed serves both the instrument screen and the HUD.
                // Keep the glass view separate from the video feed so a
                // camera can fail while the mirrors are still usable.
                int w=mirrorW,h=int(w*216./352.+.5);
                if(!backup||int(backup.width)!=w){
                    backup=target(w,h,colorFmt);backupZ=target(w,h,depthFmt);
                }
                stats.rearPixels=w;
                auto u=projection(common,rear::camera(pose.pose),352./216.,2);
                auto e=begin(cmd,backup,backupZ);e.label=@"Trunk camera";
                sky(e,u,dyn,single);
                world(e,u,a,&single);draw(e,dyn.targets,{});
                draw(e,dyn.parts,{});
                [e setRenderPipelineState:single.transparent];[e setDepthStencilState:read];
                draw(e,dyn.marks,{});
                if(u.weather.x>0.)precipitation(e,u,single);
                [e endEncoding];
            }
            updateDisplay(cmd,g,frame,dyn);
        }
        auto u=projection(common,frame.camera,double(width)/height);
        if(poolReflection){u.plane={1.f/width,1.f/height,0.f,1.f};++stats.waterMirrors;}
        if(frame.still)u.photo.x=1.f;
        auto destination=frame.still?photo.negative:resolved;
        auto e=samples>1?begin(cmd,scene,depth,destination):begin(cmd,destination,depth);
        e.label=@"Main camera";
        sky(e,u,dyn,normal);if(!frame.garage){world(e,u,a,&normal);draw(e,dyn.targets,{});}
        if(!frame.hideCar)vehicle(e,g,current,dyn,&normal,false);
        [e setRenderPipelineState:normal.transparent];
        [e setDepthStencilState:read];draw(e,dyn.marks,{});
        if(!pane&&g.reference()&&!frame.inspection&&!frame.garage){
            [e setDepthStencilState:write];
            vehicle(e,g,current,dyn,&normal,false,true);
            vehicle(e,g,current,dyn,&normal,true,true);
            [e setDepthStencilState:read];
        }
        if(u.weather.x>0.){
            precipitation(e,u,normal);
            [e setRenderPipelineState:normal.transparent];
        }
        if(!frame.hideCar)vehicle(e,g,current,dyn,&normal,true);
        draw(e,dyn.particles,{});
        if(!frame.hideCar&&v.bloom&&u.beamScale.x>0.){
            float power=std::array{0.f,.98f,1.36f,1.83f}[v.bloom];
            [e setRenderPipelineState:normal.glint];
            [e setDepthStencilState:read];
            [e setVertexBytes:&power length:sizeof(power) atIndex:6];
            [e drawPrimitives:MTLPrimitiveTypeTriangleStrip vertexStart:0 vertexCount:4 instanceCount:2];
            ++stats.draws;stats.triangles+=4;
        }
        [e endEncoding];
        if(frame.still){
            exposePrint(*frame.still,cmd,u.settings.x,v);
            projectPrint(frame,output,cmd,dyn);
            return;
        }
        // A live telephoto view for the Apron. Use the same meshes, shadows
        // and marker poses as the main view without advancing the simulation
        // or rebuilding the car, reflection probes or dynamic buffers.
        const bool spot=!pane&&frame.hud&&frame.spot.has_value();
        MTLViewport box{};
        if(spot){
            auto& view=*frame.spot;
            auto b=view.box;
            int w=max(2,int(std::round(b.w*output.width))),h=max(2,int(std::round(b.h*output.height)));
            box={std::round(b.x*output.width),std::round(b.y*output.height),double(w),double(h),0.,1.};
            if(!spotImage||int(spotImage.width)!=w||int(spotImage.height)!=h){
                spotImage=target(w,h,colorFmt);spotDepth=target(w,h,depthFmt);
            }
            stats.insetWidth=w;
            auto camera=projection(common,view.camera,double(w)/h);
            camera.settings.z=5;camera.settings.w=0;camera.filmInfo.y=2.f/h;
            Frame cut=current;cut.camera=view.camera;cut.mirror=false;
            auto lens=begin(cmd,spotImage,spotDepth);lens.label=@"Apron camera";
            sky(lens,camera,dyn,single);
            world(lens,camera,a,&single);draw(lens,dyn.targets,{});
            vehicle(lens,g,cut,dyn,&single,false);
            precipitation(lens,camera,single);
            [lens setRenderPipelineState:single.transparent];
            [lens setDepthStencilState:read];draw(lens,dyn.marks,{});
            vehicle(lens,g,cut,dyn,&single,true);
            draw(lens,dyn.particles,{});
            [lens endEncoding];
        }
        e=presentScene(cmd,output,v,frame.garage,pane);
        if(spot){
            F4 grade={.22f,.055f,0.f,1.f};
            [e setViewport:box];
            [e setFragmentBytes:&grade length:sizeof(grade) atIndex:0];
            [e setFragmentTexture:spotImage atIndex:0];[e setFragmentTexture:spotImage atIndex:1];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            MTLViewport full={0.,0.,double(output.width),double(output.height),0.,1.};
            [e setViewport:full];
        }
        overlay(e,frame,dyn);
    }
    void overlay(Enc e,const Frame& frame,FrameResources& dyn){
        // Composite the full-screen gradients, native text and the
        // small live shapes in order, using a single dynamic buffer.
        bool bitmap=frame.hud&&(inkOnCanvas||uiTriangles.empty()||!typeMap);
        size_t back=bitmap&&typeMap?uiBackground.size():0;
        size_t front=frame.hud&&typeMap?uiTriangles.size():0;
        if(back||front){
            auto size=(back+front)*sizeof(InkVertex);
            if(!dyn.ink||dyn.ink.length<size)dyn.ink=[device newBufferWithLength:std::max(size_t(245760),size*2) options:MTLResourceStorageModeShared];
            auto* p=static_cast<InkVertex*>(dyn.ink.contents);
            if(back)memcpy(p,uiBackground.data(),back*sizeof(InkVertex));
            if(front)memcpy(p+back,uiTriangles.data(),front*sizeof(InkVertex));
        }
        auto layer=[&](size_t start,size_t n){
            [e setRenderPipelineState:inkPipe];
            [e setVertexBuffer:dyn.ink offset:0 atIndex:0];[e setFragmentTexture:typeMap atIndex:0];
            [e setFragmentTexture:frame.reverseView&&backup?backup:fallback atIndex:1];
            [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:start vertexCount:n];
        };
        if(back)layer(0,back);
        if(bitmap){
            [e setRenderPipelineState:overlayPipe];
            [e setFragmentTexture:hudMap atIndex:0];[e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        }
        if(front)layer(back,front);
        [e endEncoding];
    }
    void render(const Game& driver,const Frame& frame,Texture output,id<CAMetalDrawable> drawable,bool wait,std::shared_ptr<FrameClock> clock){
        auto beginCPU=steady_clock::now();
        int views=frame.original?2:1;
        // Reserve one dynamic buffer slot per view. Reusing the first slot
        // before the GPU finishes would overwrite its panels and tire tracks.
        for(int i=0;i<views;i++)dispatch_semaphore_wait(limit,DISPATCH_TIME_FOREVER);
        stats={};stats.views=views;
        if(views==1&&lanes[1].track.enabled)lanes[1]=Lane{};
        auto cmd=[queue commandBuffer];
        cmd.label=@"Proving Ground";
        try{
            if(frame.original){
                Frame left=frame;
                left.preview.reset();left.original.reset();left.interpolated.reset();
                left.camera=frame.originalCamera;left.hud=false;
                encodeScene(*frame.original,left,output,cmd,-1);
            }
            encodeScene(driver,frame,output,cmd,views==2?1:0);
        }catch(...){
            for(int i=0;i<views;i++)dispatch_semaphore_signal(limit);
            throw;
        }
        auto token=limit;auto result=timing;
        [cmd addCompletedHandler:^(id<MTLCommandBuffer> done){
            result->elapsed.store((done.GPUEndTime-done.GPUStartTime)*1000);
            if(clock){
                clock->start=done.GPUStartTime;
                clock->end=done.GPUEndTime;
                clock->valid=!done.error&&clock->end>clock->start&&clock->start>0.;
                clock->ready.store(true,std::memory_order_release);
            }
            if(done.error)NSLog(@"Render failed: %@",done.error);
            for(int i=0;i<views;i++)dispatch_semaphore_signal(token);
        }];
        if(drawable){
            if(frame.earliestDisplay>0.&&frame.earliestDisplay>CACurrentMediaTime())
                [cmd presentDrawable:drawable atTime:frame.earliestDisplay];
            else [cmd presentDrawable:drawable];
        }
        [cmd commit];
        if(wait){
            [cmd waitUntilCompleted];
            if(cmd.error)throw std::runtime_error(cmd.error.localizedDescription.UTF8String);
        }
        stats.frame=duration<double,std::milli>(steady_clock::now()-beginCPU).count();
        stats.gpu=timing->elapsed;
    }
};
Renderer::Renderer(id<MTLDevice> d,const fs::path& shader,ScenePrep* prep):impl(std::make_unique<Internal>(d,shader,prep)){}
Renderer::~Renderer()=default;
void Renderer::atlas(const Bitmap& map){impl->updateCanvas(map,impl->signMap,true);}
void Renderer::typeAtlas(const Bitmap& map,const ui::PaintList& fonts){
    auto& p=*impl;
    p.updateCanvas(map,p.typeMap,true);
    if(!p.displayBase){
        Bitmap face(900,555);
        displayFace(face);p.updateCanvas(face,p.displayBase);
        p.displayImage=p.target(int(face.width),int(face.height),colorFmt,1,false,true);
    }
    p.display.glyphs=fonts.glyphs;
    p.display.ready=true;
}
void Renderer::hud(const std::vector<InkVertex>& data,bool onCanvas){
    impl->uiTriangles=data;impl->inkOnCanvas=onCanvas;impl->hudRevision++;
}
void Renderer::hud(const Bitmap& map,const std::vector<InkVertex>& background){
    impl->uiBackground=background;
    impl->uiTriangles.clear();impl->inkOnCanvas=false;impl->updateCanvas(map,impl->hudMap);impl->hudRevision++;
}
uint64_t Renderer::hudRevision()const{return impl->hudRevision;}
void Renderer::dash(const Bitmap& map){impl->updateCanvas(map,impl->dashMap);}
void Renderer::render(const Game& g,const Frame& f,id<MTLTexture> output,id<CAMetalDrawable> drawable,bool wait,std::shared_ptr<FrameClock> clock){impl->render(g,f,output,drawable,wait,std::move(clock));}
Stats Renderer::stats()const{return impl->stats;}
ReflectionRange Renderer::sampleReflections()const{
    auto& p=*impl;
    auto env=p.env;
    if(!env||env.pixelFormat!=probeFmt)throw std::runtime_error("No painted surface");
    size_t n=env.width,row=n*8,slice=n*row;
    auto data=[p.device newBufferWithLength:6*slice options:MTLResourceStorageModeShared];
    if(!data)throw std::runtime_error("Can't allocate the reflection readback");
    auto cmd=[p.queue commandBuffer];
    auto blit=[cmd blitCommandEncoder];
    for(size_t face=0;face<6;++face){
        [blit copyFromTexture:env sourceSlice:face sourceLevel:0 sourceOrigin:MTLOriginMake(0,0,0)
             sourceSize:MTLSizeMake(n,n,1) toBuffer:data destinationOffset:face*slice
             destinationBytesPerRow:row destinationBytesPerImage:slice];
    }
    [blit endEncoding];[cmd commit];[cmd waitUntilCompleted];
    if(cmd.error)throw std::runtime_error("Can't read paint reflections");
    ReflectionRange range;
    auto values=static_cast<const _Float16*>(data.contents);
    for(size_t i=0;i<6*n*n;++i){
        for(int channel=0;channel<3;++channel){
            float value=values[i*4+channel];
            ++range.readings;
            if(!(value>=0.f&&value<=1024.f))++range.invalid;
            else range.peak=max(range.peak,value);
        }
    }
    return range;
}
std::vector<Vertex> Renderer::fabric()const{
    auto& p=*impl;
    if(!p.idFrame)throw std::runtime_error("No displayed surface");
    auto& f=p.dyn[(p.idFrame-1)%3];
    if(!f.bags.count)return {};
    auto buffer=f.bags.verts;
    auto data=[p.device newBufferWithLength:buffer.length options:MTLResourceStorageModeShared];
    auto cmd=[p.queue commandBuffer];
    auto blit=[cmd blitCommandEncoder];
    [blit copyFromBuffer:buffer sourceOffset:0 toBuffer:data destinationOffset:0 size:buffer.length];
    [blit endEncoding];[cmd commit];[cmd waitUntilCompleted];
    if(cmd.error)throw std::runtime_error("Can't read back restraint fabric");
    const auto* v=static_cast<const Vertex*>(data.contents);
    std::vector<Vertex> result;
    for(int i=0;i<7;++i)if(f.cloth.age[i].x>0.f){
        auto part=restraints().pieces[i];
        result.insert(result.end(),v+part.vertex,v+part.vertex+part.vertices);
    }
    return result;
}
const Mesh& Renderer::bumper()const{return impl->bumper;}
SkinSurvey Renderer::surface()const{
    auto& p=*impl;
    if(!p.idFrame)throw std::runtime_error("No displayed surface");
    auto& f=p.dyn[(p.idFrame-1)%3];
    id<MTLBuffer> data=[p.device newBufferWithLength:f.skin.length+f.normals.length options:MTLResourceStorageModeShared];
    auto cmd=[p.queue commandBuffer];
    auto blit=[cmd blitCommandEncoder];
    [blit copyFromBuffer:f.skin sourceOffset:0 toBuffer:data destinationOffset:0 size:f.skin.length];
    [blit copyFromBuffer:f.normals sourceOffset:0 toBuffer:data destinationOffset:f.skin.length size:f.normals.length];
    [blit endEncoding];[cmd commit];[cmd waitUntilCompleted];
    if(cmd.error)throw std::runtime_error("Can't read back displayed surface");
    const auto* joints=static_cast<const Joint*>(data.contents);
    const auto* normals=reinterpret_cast<const F4*>(joints+p.deformCount);
    const auto* binding=static_cast<const SkinBinding*>(p.bindings.contents);
    SkinSurvey s;s.samples.reserve(p.deformCount);
    auto pack=[](F4 v)->F3{return V{v.x,v.y,v.z};};
    for(size_t i=0;i<p.deformCount;++i)
        s.samples.push_back({binding[i].p,pack(joints[i].offset),pack(normals[i]),binding[i].code,joints[i].scratch.w});
    for(auto* mesh:{&p.assets.shell,&p.assets.windows,&p.assets.cabin,&p.assets.seats,&p.assets.dash}){
        const auto* v=static_cast<const Vertex*>(mesh->verts.contents);
        const auto* index=static_cast<const uint32_t*>(mesh->indices.contents);
        for(size_t i=0;i<mesh->count;i++)s.faces.push_back(v[index[i]].joints);
    }
    return s;
}
void Renderer::survey(ScenePath path){
    // Only the image comparisons need a second copy, including all
    // vertex attributes, as submitted by the previous renderer.
    auto& assets=impl->assets;
    if(path<ScenePath::Packed&&!assets.referenceVerts){
        auto prepare=[&](Pass& pass,int count,MTLPixelFormat format=colorFmt){
            pass.referenceLane=impl->pipeline(@"meshPass",@"referenceLane",count,0,format);
        };
        prepare(impl->single,1);
        if(impl->allow2)prepare(impl->dual,2);
        if(impl->allow4)prepare(impl->quad,4);
        prepare(impl->radiance,1,probeFmt);
        prepare(impl->preview,impl->allow4?4:impl->allow2?2:1,probeFmt);
        World original;ground(original);
        auto& v=original.mesh.vertices;
        assets.referenceVerts=[impl->device newBufferWithBytes:v.data() length:v.size()*sizeof(Vertex)
                                                      options:MTLResourceStorageModeShared];
        if(!assets.referenceVerts)throw std::runtime_error("Terrain reference allocation failed");
    }
    if(path==ScenePath::DirectTrees&&!impl->single.singlePassTrees){
        auto prepare=[&](Pass& pass,int count,MTLPixelFormat format=colorFmt){
            pass.singlePassTrees=impl->pipeline(@"crownPass",@"singlePassTrees",count,0,format);
        };
        prepare(impl->single,1);
        if(impl->allow2)prepare(impl->dual,2);
        if(impl->allow4)prepare(impl->quad,4);
        prepare(impl->radiance,1,probeFmt);
        prepare(impl->preview,impl->allow4?4:impl->allow2?2:1,probeFmt);
    }
    impl->path=path;
    // Include all six reflection faces in each test image.
    for(auto& cache:impl->reflections)cache.refresh=true;
}
static Bitmap readTexture(auto& p,Texture t){
    if(!t)throw std::runtime_error("Missing image");
    auto read=p.tex(int(t.width),int(t.height),colorFmt,false);
    if(!read)throw std::runtime_error("Image readback allocation failed");
    auto cmd=[p.queue commandBuffer];
    auto b=[cmd blitCommandEncoder];
    [b copyFromTexture:t sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0,0,0)
           sourceSize:MTLSizeMake(t.width,t.height,1) toTexture:read destinationSlice:0
           destinationLevel:0 destinationOrigin:MTLOriginMake(0,0,0)];
    [b endEncoding];[cmd commit];[cmd waitUntilCompleted];
    if(cmd.error)throw std::runtime_error("Image readback failed");
    Bitmap result(t.width,t.height);
    [read getBytes:result.bytes.data() bytesPerRow:t.width*4 fromRegion:MTLRegionMake2D(0,0,t.width,t.height) mipmapLevel:0];
    return result;
}
Bitmap Renderer::mirrors()const{return readTexture(*impl,impl->mirror);}
Bitmap Renderer::instruments()const{return readTexture(*impl,impl->dashMap);}
Bitmap Renderer::takePrint(){
    if(!impl->photo.printable)throw std::runtime_error("Photo exposure is incomplete");
    impl->photo.printable=false;
    return readTexture(*impl,impl->photo.paper);
}
void Renderer::releasePrint(){impl->releasePrint();}
Bitmap Renderer::capture(const Game& g,const Frame& f,int w,int h){
    Texture texture;
    auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:colorFmt width:w height:h mipmapped:NO];
    desc.storageMode=MTLStorageModeShared;desc.usage=MTLTextureUsageRenderTarget|MTLTextureUsageShaderRead;
    texture=[impl->device newTextureWithDescriptor:desc];
    render(g,f,texture);
    Bitmap bitmap(w,h);
    [texture getBytes:bitmap.bytes.data() bytesPerRow:w*4 fromRegion:MTLRegionMake2D(0,0,w,h) mipmapLevel:0];
    return bitmap;
}
}
