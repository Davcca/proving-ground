#pragma once
#include "overlay.hpp"
#include <cstdarg>
namespace pg::art::ui {
using std::string;
constexpr RGB white=0xf5f6f7,muted=0xb9c4c7,accent=0xff672e,ice=0x75e7ce,night=0x11161a,slate=0x22292c;
inline NSColor* color(RGB hex,double alpha=1){
    return [NSColor colorWithSRGBRed:((hex>>16)&255)/255. green:((hex>>8)&255)/255. blue:(hex&255)/255. alpha:sat(alpha)];
}
// Require every HUD value to match its placeholder in all build types.
[[gnu::format(printf,1,2)]]
inline string fmt(const char* format,...){
    char buf[512];va_list ap;va_start(ap,format);std::vsnprintf(buf,sizeof(buf),format,ap);va_end(ap);return buf;
}
inline CGContextRef ctx(){return NSGraphicsContext.currentContext.CGContext;}
struct Scope {
    Scope(double x=0,double y=0,double scale=1){CGContextSaveGState(ctx());CGContextTranslateCTM(ctx(),x,y);CGContextScaleCTM(ctx(),scale,scale);}
    ~Scope(){CGContextRestoreGState(ctx());}
};
inline void rect(double x,double y,double w,double h,RGB tint,double alpha=1,double radius=0){
    if(stream)return stream->box(x,y,w,h,tint,alpha,radius);
    [color(tint,alpha) setFill];
    if(radius>0)[[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(x,y,w,h) xRadius:radius yRadius:radius] fill];
    else CGContextFillRect(ctx(),CGRectMake(x,y,w,h));
}
inline void border(double x,double y,double w,double h,RGB tint,double alpha=1.,double r=0,double line=1){
    if(stream)return stream->box(x,y,w,h,tint,alpha,r,line);
    [color(tint,alpha) setStroke];
    NSBezierPath* p=[NSBezierPath bezierPathWithRoundedRect:NSMakeRect(x,y,w,h) xRadius:r yRadius:r];
    p.lineWidth=line;[p stroke];
}
inline void circle(double x,double y,double r,RGB tint,double alpha=1){
    if(stream)return stream->box(x-r,y-r,2*r,2*r,tint,alpha,r);
    [color(tint,alpha) setFill];CGContextFillEllipseInRect(ctx(),CGRectMake(x-r,y-r,2*r,2*r));
}
inline void stroke(const std::vector<V>& points,RGB tint,double width=1,double alpha=1,bool close=false){
    if(points.empty())return;
    if(stream)return stream->lines(points,tint,width,alpha,close);
    auto c=ctx();[color(tint,alpha) setStroke];
    CGContextSetLineWidth(c,width);CGContextSetLineJoin(c,kCGLineJoinRound);CGContextSetLineCap(c,kCGLineCapRound);
    CGContextBeginPath(c);CGContextMoveToPoint(c,points[0].x,points[0].y);
    for(size_t i=1;i<points.size();i++)CGContextAddLineToPoint(c,points[i].x,points[i].y);
    if(close)CGContextClosePath(c);CGContextStrokePath(c);
}
// Core Graphics already rounds strokes. Join the separate Metal quads
// on thick map lines so a tight bend cannot expose a black seam.
inline void routeStroke(const std::vector<V>& points,RGB tint,double width){
    stroke(points,tint,width);
    if(stream)for(auto p:points)circle(p.x,p.y,width*.5,tint);
}
inline void polygon(const std::vector<V>& pts,RGB tint,double alpha=1){
    if(pts.empty())return;
    if(stream)return stream->poly(pts,tint,alpha);
    auto c=ctx();[color(tint,alpha) setFill];CGContextBeginPath(c);CGContextMoveToPoint(c,pts[0].x,pts[0].y);
    for(auto p:pts)CGContextAddLineToPoint(c,p.x,p.y);
    CGContextClosePath(c);CGContextFillPath(c);
}
enum Font {Regular,Medium,Bold,Heavy,Mono,Digits,Black,Light};
inline NSFont* font(double size,Font face){
    if(face==Mono)return [NSFont monospacedSystemFontOfSize:size weight:NSFontWeightMedium];
    if(face==Digits)return [NSFont monospacedDigitSystemFontOfSize:size weight:NSFontWeightSemibold];
    CGFloat w=face==Bold?NSFontWeightBold:face==Medium?NSFontWeightMedium:face==Heavy?NSFontWeightHeavy:
              face==Light?NSFontWeightLight:face==Black?NSFontWeightBlack:NSFontWeightRegular;
    return [NSFont systemFontOfSize:size weight:w];
}
inline double text(string str,double x,double y,double size,RGB tint=white,Font face=Regular,double align=0,double kern=0,double alpha=1,double maxW=0){
    if(stream)return stream->label(str,x,y,size,tint,face,align,kern,alpha,maxW);
    NSString* ns=[NSString stringWithUTF8String:str.c_str()];if(!ns)return 0;
    NSDictionary* attrs=@{NSFontAttributeName:font(size,face),NSForegroundColorAttributeName:color(tint,alpha),NSKernAttributeName:@(kern)};
    NSSize s=[ns sizeWithAttributes:attrs];
    if(alpha<=0.)return maxW>0?min(maxW,double(s.width)):double(s.width);
    if(maxW>0&&s.width>maxW){Scope scope(x,y,maxW/s.width);text(str,0,0,size,tint,face,align,kern,alpha);return maxW;}
    [ns drawAtPoint:NSMakePoint(x-align*s.width,y-.5*s.height) withAttributes:attrs];
    return s.width;
}
inline string stamp(double t){
    // Round once, before splitting into minutes and seconds.
    auto cs=std::llround(t*100.);
    return fmt("%lld:%02lld.%02lld",cs/6000,cs/100%60,cs%100);
}
inline void gradient(double x,double y,double w,double h,RGB a,RGB b,double opA,double opB,bool vertical=false){
    if(stream)return stream->gradient(x,y,w,h,a,b,opA,opB,vertical);
    NSGradient* gradient=[[NSGradient alloc] initWithStartingColor:color(a,opA) endingColor:color(b,opB)];
    [gradient drawInRect:NSMakeRect(x,y,w,h) angle:vertical?90:0];
}
inline void emblem(double x,double y,double size,RGB tint=accent){
    auto at=[&](double u,double v){return V{x+u*size/32.,y+v*size/32.};};
    polygon({at(0,27),at(12,5),at(19,5),at(7,27)},tint);
    polygon({at(11,27),at(23,5),at(30,5),at(18,27)},tint);
    polygon({at(22,27),at(29,14),at(32,20),at(29,27)},tint);
}
}
