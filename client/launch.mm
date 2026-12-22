#import "boot_screen.hpp"
#include "draw.hpp"
#include "crash.hpp"
#import <QuartzCore/QuartzCore.h>

using namespace pg;
using namespace pg::art;
namespace pg::art {
const char* launchLabel(ScenePrep::Step step){
    static constexpr std::array labels={
        "Preparing Metal shaders", "Mixing road surfaces", "Assembling the car",
        "Building the proving ground", "Finishing lighting", "Opening the garage", "Ready"
    };
    static_assert(labels.size()==ScenePrep::Count);
    return labels[step];
}
namespace {
using namespace ui;
constexpr double plateW=1090.,plateH=670.;
constexpr RGB edge=0xb3ddeb,wire=0x86b2c7;
struct View {
    static V at(V p){
        // Camera over the front left corner. Both the structure and the
        // drafting marks below the car use the same axle coordinates.
        constexpr double c=.663,s=.7487,u=.339,v=.9408;
        double x=p.x-1.383,h=p.z-.68,d=c*x+s*p.y;
        double scale=195./(1.-(v*d+u*h)/16.);
        return {552.+scale*(c*p.y-s*x),308.+scale*(u*d-v*h)};
    }
    static void link(V a,V b,RGB ink,double alpha,double width){
        V p=at(a),q=at(b);
        auto cg=ctx();
        CGContextSetRGBStrokeColor(cg,(ink>>16)/255.,((ink>>8)&255)/255.,(ink&255)/255.,alpha);
        CGContextSetLineWidth(cg,width);
        CGContextMoveToPoint(cg,p.x,p.y);CGContextAddLineToPoint(cg,q.x,q.y);
        CGContextStrokePath(cg);
    }
    static void pin(V p,RGB ink,double r,double a){
        auto v=at(p);
        auto cg=ctx();
        CGContextSetRGBFillColor(cg,(ink>>16)/255.,((ink>>8)&255)/255.,(ink&255)/255.,a);
        CGContextFillEllipseInRect(cg,CGRectMake(v.x-r,v.y-r,2*r,2*r));
    }
    static void ground(){
        for(int k=-5;k<=5;++k){
            double x=1.375+k*.5;
            link({x,-1.23,0},{x,1.52,0},wire,.15,.78);
        }
        for(int k=-2;k<=3;++k)link({-1.3,k*.5,0},{4.06,k*.5,0},wire,.15,.78);
        for(double x:{0.,spec::base}){
            link({x,-1.33,0},{x,1.70,0},wire,.4,.92);
            link({x,1.29,0},{x,1.54,0},edge,.87,1.65);
            link({x-.12,1.42,0},{x+.12,1.42,0},edge,.87,1.65);
        }
        link({0.,1.42,0},{spec::base,1.42,0},wire,.58,1.);
        for(double y:{-spec::half,spec::half})
            for(double x:{0.,spec::base}){
                std::vector<V> oval;
                for(int i=0;i<48;++i){
                    double a=i*(pi/24.);
                    oval.push_back(at({x+.31*cos(a),y+.15*sin(a),0}));
                }
                polygon(oval,0x040a0f,.84);
            }
    }
    static void wheel(double x,double side){
        const double w=spec::section*.5;
        auto point=[&](double r,double y,double theta){
            return V{x+r*cos(theta),side*(spec::half+y),spec::hub+r*sin(theta)};
        };
        bool near=side>0.;
        auto rim=[&](double r,double y,double a,double line,bool fill){
            std::vector<V> points;
            for(int i=0;i<72;++i)points.push_back(at(point(r,y,i*pi/36.)));
            if(fill)polygon(points,0x0c1820,near?.94:.87);
            stroke(points,edge,line,a*(near?1.:.34),true);
        };
        rim(spec::radius,-w*.76,.69,1.4,true);
        for(int i=0;i<64;i++){
            double t=i*pi/32.;
            link(point(spec::radius,-w*.76,t),point(spec::radius,w*.76,t),wire,near?.34:.15,.87);
        }
        rim(spec::radius,w*.76,.96,1.65,true);
        rim(spec::radius*.94,w,.55,1.,false);
        rim(spec::rim,w,.95,1.7,false);
        rim(spec::rim-.02,w,.63,1.15,false);
        rim(.066,w,.88,1.2,false);
        rim(.038,w,.73,1.25,false);
        for(int i=0;i<10;i++){
            double t=i*pi/5.+.14;
            for(double l:{-.05,.05})
                link(point(.066,w,t),point(spec::rim-.02,w,t+l+.08),edge,near?.82:.4,.96);
            if(i%2==0)pin(point(.053,w,t),edge,1.57,near?.9:.34);
        }
    }
    static void structure(){
        const auto& f=frameDef();
        auto hot=[](Zone z){
            return z==Zone::FrontRail||z==Zone::UpperRail||z==Zone::CrashBox||
                   z==Zone::Reinforcement||z==Zone::LowerBox||z==Zone::LowerBeam;
        };
        // Surface, substructure, front crush members, visible skin.
        // Never sample the artist mesh or open a player save to draw this.
        for(int pass=0;pass<4;++pass){
            for(const auto& m:f.links){
                const auto& a=f.patch[m.a];
                const auto& b=f.patch[m.b];
                const auto v=(a.at+b.at)*.5;
                bool skin=m.a<f.outer&&m.b<f.outer;
                bool far=skin&&(v.y<-.01&&v.z<1.17&&v.x<3.12);
                bool highlight=hot(a.zone)&&hot(b.zone);
                if((far?0:skin?3:highlight?2:1)!=pass)continue;
                bool seam=m.kind==JointType::Seam;
                bool main=m.kind==JointType::Membrane||m.kind==JointType::Beam;
                if(pass==3){
                    double fade=glazing(a.zone)?.50:v.z<.24?.34:1.;
                    link(a.at,b.at,seam?white:edge,fade*(seam?.85:main?.69:.17),seam?1.38:main?1.:.8);
                }else if(highlight){
                    link(a.at,b.at,accent,v.y<0?.46:.79,main?2.:1.19);
                }else link(a.at,b.at,wire,far?.115:main?.26:.10,main?.99:.74);
            }
            if(pass==0){
                for(auto& face:f.faces){
                    auto a=f.patch[face[0]].at,b=f.patch[face[1]].at,c=f.patch[face[2]].at;
                    if((a+b+c).z>2.2)polygon({at(a),at(b),at(c)},0x52819b,.077);
                }
            }
        }
        for(auto& p:f.patch){
            if(hot(p.zone))pin(p.at,0xff965a,2.1,.94);
            else if(isSkin(p.zone)&&p.at.z>.22&&(p.at.y>.04||p.at.x>3.32||p.at.z>1.17))
                pin(p.at,white,1.25,glazing(p.zone)?.55:.91);
        }
    }
    static CGImageRef plate(){
        Bitmap map(2*plateW,2*plateH);
        map.draw([]{
            Scope scale(0.,0.,2.);
            ground();
            for(double x:{0.,spec::base})wheel(x,-1.);
            structure();
            for(double x:{0.,spec::base})wheel(x,1.);
        });
        // The illustration is cached once. Animation and resizing need no
        // further traversal of the frame or drawing of its 13k connections.
        auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        auto cg=CGBitmapContextCreate(map.bytes.data(),map.width,map.height,8,map.width*4,space,
                            uint32_t(kCGImageAlphaPremultipliedFirst)|uint32_t(kCGBitmapByteOrder32Little));
        CGColorSpaceRelease(space);
        if(!cg)return nullptr;
        auto img=CGBitmapContextCreateImage(cg);CGContextRelease(cg);
        return img;
    }
};

NSRect illustration(double w,double h,double k){
    double H=h/k;
    bool upright=H>=1138.;
    double scale=(upright?std::min(1.43,(H-510.)/plateH):1.)*k;
    return NSMakeRect(.5*w-(upright?.5*plateW*scale:321.*k),
                      h*(upright?.57:.47)-plateH*.5*scale,plateW*scale,plateH*scale);
}
void picture(double w,double h,ScenePrep::Step stage){
    const auto& rig=frameDef();
    // Work in points, constrained on both axes to preserve the proportions
    // of the drawing when the user resizes or enters full screen mid-load.
    double k=std::min(w/1600.,h/830.);
    double H=h/k,W=w/k,y=H*.47,left=W*.5-730.;
    bool upright=H>=1138.;
    Scope fit(0,0,k);
    rect(0,0,W,H,0x101a21);
    const double inset=std::min(86.,H*.088),top=inset,bottom=H-inset;
    emblem(left,top-25,58);
    text("VEHICLE DYNAMICS",left+83,top+5,18,muted,Heavy,0,2.4);
    text(fmt("%.0f Hz",1./spec::tick),left+1460.,top+5,21,white,Mono,1);
    if(upright){
        text("PROVING GROUND",W*.5,H*.189,128,white,Black,.5,-5.,1,1320.);
        text(fmt("%d nodes   /   %d links",int(rig.patch.size()),int(rig.links.size())),W*.5,H*.189+105.,26,muted,Mono,.5);
    }else{
        text("PROVING",left-4,y-79,112,white,Black,0,-4.,1,478);
        text("GROUND",left-4,y+14,112,white,Black,0,-4.,1,478);
        text(fmt("%d nodes",int(rig.patch.size())),left+3,y+126,22,muted,Mono);
        text("/",left+164.,y+126,23,accent,Heavy);
        text(fmt("%d links",int(rig.links.size())),left+200.,y+126,22,muted,Mono);
    }
    for(int i=0;i<ScenePrep::Count;++i)
        rect(left+i*209.,bottom-46,202.,3.,i<=stage?accent:edge,i<=stage?1.:.2);
    text(launchLabel(stage),left+2,bottom,24,white,Medium);
    text(fmt("%02d / %02d",stage+1,int(ScenePrep::Count)),left+1460.,bottom,20,muted,Mono,1);
}
}
}
@implementation PGLaunchView {
    NSView* _art;
    NSView* _pulse;
}
- (instancetype)initWithFrame:(NSRect)frame{
    self=[super initWithFrame:frame];
    if(self){
        self.wantsLayer=YES;
        // The illustration stays at twice its nominal resolution. Let
        // the compositor resample it on resize. Redrawing a scaled image
        // in an extended-range window can block the event loop for 200 ms.
        if(auto image=View::plate()){
            _art=[NSView new];
            CALayer* layer=[CALayer layer];
            layer.contents=(__bridge id)image;
            layer.minificationFilter=kCAFilterTrilinear;
            layer.contentsGravity=kCAGravityResize;
            _art.layer=layer;
            _art.wantsLayer=YES;
            [self addSubview:_art];
            CGImageRelease(image);
        }
        self.autoresizingMask=NSViewWidthSizable|NSViewHeightSizable;
        self.layerContentsRedrawPolicy=NSViewLayerContentsRedrawDuringViewResize;
        if(!NSWorkspace.sharedWorkspace.accessibilityDisplayShouldReduceMotion){
            _pulse=[NSView new];
            _pulse.wantsLayer=YES;
            _pulse.layer.backgroundColor=NSColor.whiteColor.CGColor;
            CABasicAnimation* glow=[CABasicAnimation animationWithKeyPath:@"opacity"];
            glow.fromValue=@0.;glow.toValue=@.48;glow.duration=.62;glow.autoreverses=YES;glow.repeatCount=HUGE_VALF;
            glow.timingFunction=[CAMediaTimingFunction functionWithName:kCAMediaTimingFunctionEaseInEaseOut];
            _pulse.layer.opacity=0.;
            [_pulse.layer addAnimation:glow forKey:@"activity"];
            [self addSubview:_pulse];
        }
        [self setAccessibilityElement:YES];
        [self setAccessibilityRole:NSAccessibilityStaticTextRole];
        [self setStep:ScenePrep::Metal];
    }
    return self;
}
- (BOOL)isFlipped{return YES;}
- (BOOL)acceptsFirstResponder{return YES;}
- (void)keyDown:(NSEvent*)event{(void)event;}
- (void)keyUp:(NSEvent*)event{(void)event;}
- (BOOL)isOpaque{return YES;}
- (NSView*)hitTest:(NSPoint)point{(void)point;return nil;}
- (void)layout{
    [super layout];
    auto size=self.bounds.size;double k=std::min(size.width/1600.,size.height/830.);
    if(k<=0.)return;
    _art.frame=illustration(size.width,size.height,k);
    if(!_pulse)return;
    double bottom=size.height-std::min(86.*k,size.height*.088);
    _pulse.frame=NSMakeRect(size.width*.5+(int(_step)*209.-730.)*k,bottom-46.*k,202.*k,3.*k);
}
- (void)setStep:(ScenePrep::Step)value{
    _step=value;
    self.needsLayout=YES;
    NSString* status=[NSString stringWithUTF8String:launchLabel(value)];
    [self setAccessibilityLabel:[@"Proving Ground. " stringByAppendingString:status]];
    // This layer only contains type and solid fills. Invalidating part
    // of it makes Core Animation copy the previous HDR backing store.
    self.needsDisplay=YES;
}
- (void)drawRect:(NSRect)dirty{
    (void)dirty;
    auto size=self.bounds.size;
    if(size.width<1||size.height<1)return;
    picture(size.width,size.height,_step);
    if(!_paints++)_firstPaint=CACurrentMediaTime();
}
@end
