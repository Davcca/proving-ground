#include "draw.hpp"
namespace pg::art::ui {
namespace {
constexpr int sizeX=2048,sizeY=3456;
constexpr int em=47,big=144,largeDigits=960,lineY=1980;
constexpr V mapOrigin{24,2232};
constexpr char32_t symbols[]=U"°→←↑↓−–×·±″…↔‹›≤≥Δ≈—’μµ•";
constexpr int count=95+int(std::size(symbols))-1;
static_assert(count*8<=largeDigits&&((count*8+31)/32)*66<=lineY&&lineY+204<mapOrigin.y);
unsigned code(const std::string& str,size_t& pos){
    unsigned b=uint8_t(str[pos++]);if(b<128)return b;
    int n=b<224?1:b<240?2:3;b&=(1u<<(6-n))-1;
    for(int k=0;k<n&&pos<str.size();k++)b=b*64+(uint8_t(str[pos++])&63);
    return b;
}
int index(unsigned c){
    if(c>=32&&c<=126)return c-32;
    for(int i=0;i<count-95;i++)if(symbols[i]==c)return 95+i;
    return '?'-32;
}
}
Bitmap PaintList::rasterize(const std::function<void()>& paintMap){
    Bitmap sheet(sizeX,sizeY);
    sheet.draw([&]{
        for(int face=0;face<8;face++){
            @autoreleasepool{
                NSDictionary* attrs=@{NSFontAttributeName:font(em,Font(face)),NSForegroundColorAttributeName:NSColor.whiteColor};
                for(int i=0;i<count;i++){
                    unichar cp=i<95?i+32:symbols[i-95];
                    NSString* g=[NSString stringWithCharacters:&cp length:1];
                    NSSize sz=[g sizeWithAttributes:attrs];
                    int id=face*count+i,x=id%32*64,y=id/32*66;
                    glyphs[id]={float(x),float(y),64,66,float(sz.width)};
                    [g drawAtPoint:NSMakePoint(x+(64-sz.width)*.5,y+(66-sz.height)*.5) withAttributes:attrs];
                }
            }
        }
        NSDictionary* digits=@{NSFontAttributeName:font(big,Digits),NSForegroundColorAttributeName:NSColor.whiteColor};
        for(int i=0;i<10;i++){
            NSString* label=[NSString stringWithFormat:@"%d",i];
            auto sz=[label sizeWithAttributes:digits];
            glyphs[largeDigits+i]={float(i*160),lineY,160,204,float(sz.width)};
            [label drawAtPoint:NSMakePoint(i*160+80-sz.width*.5,lineY+102-sz.height*.5) withAttributes:digits];
        }
        {Scope offset(mapOrigin.x,mapOrigin.y);paintMap();}
    });
    return sheet;
}
void PaintList::upload(Renderer& r,const Bitmap& sheet){
    r.typeAtlas(sheet,*this);
    triangles.reserve(6000);ready=true;
}
void PaintList::begin(double w,double h){width=w;height=h;triangles.clear();stream=this;}
void PaintList::submit(Renderer& r,bool onCanvas){stream=nullptr;r.hud(triangles,onCanvas);}
InkVertex PaintList::vertex(V p,RGB tint,double alpha,V uv,V center,V half,double radius,double edge){
    return {float(2*p.x/width-1),float(1-2*p.y/height),float(uv.x/sizeX),float(uv.y/sizeY),
            float(p.x-center.x),float(p.y-center.y),float(half.x),float(half.y),float(radius),float(edge),pack(tint,alpha)};
}
void PaintList::quad(InkVertex a,InkVertex b,InkVertex c,InkVertex d){
    triangles.insert(triangles.end(),{a,b,c,a,c,d});
}
void PaintList::box(double x,double y,double w,double h,RGB tint,double a,double r,double edge){
    if(h<=0||w<=0)return;
    V half{w*.5,h*.5};V center={x+half.x,y+half.y};
    auto corner=[&](double u,double v){return vertex({u,v},tint,a,{-1,-1},center,half,min({r,half.x,half.y}),edge);};
    quad(corner(x,y),corner(x+w,y),corner(x+w,y+h),corner(x,y+h));
}
void PaintList::gradient(double x,double y,double w,double h,RGB a,RGB b,double opA,double opB,bool vertical){
    quad(vertex({x,y},a,opA),vertex({x+w,y},vertical?a:b,vertical?opA:opB),vertex({x+w,y+h},b,opB),vertex({x,y+h},vertical?b:a,vertical?opB:opA));
}
void PaintList::poly(const std::vector<V>& points,RGB tint,double a){
    if(points.size()<3)return;
    // The marker notch is a fan about its reflex vertex.
    int n=int(points.size());int anchor=n==4?2:0;
    for(int i=1;i<n-1;i++){
        triangles.push_back(vertex(points[anchor],tint,a));
        triangles.push_back(vertex(points[(anchor+i)%n],tint,a));
        triangles.push_back(vertex(points[(anchor+i+1)%n],tint,a));
    }
}
void PaintList::lines(const std::vector<V>& pts,RGB tint,double width,double alpha,bool close){
    for(size_t i=1;i<pts.size()+size_t(close);i++){
        auto a=pts[i-1],b=pts[i%pts.size()],n=unit(left(b-a))*width*.5;
        quad(vertex(a-n,tint,alpha),vertex(b-n,tint,alpha),vertex(b+n,tint,alpha),vertex(a+n,tint,alpha));
    }
}
double PaintList::label(const std::string& s,double x,double y,double size,RGB tint,int face,double align,double kern,double alpha,double maxW){
    struct Letter {int id;double scale;};
    std::array<Letter,512> ids;size_t n=0;
    double w=0;
    for(size_t k=0;k<s.size()&&n<ids.size();){
        unsigned c=code(s,k);
        bool large=face==Digits&&size>55&&c>=48&&c<=57;
        int idx=large?largeDigits+c-48:face*count+index(c);
        double scale=size/(large?big:em);
        ids[n++]={idx,scale};
        w+=glyphs[idx].advance*scale+kern;
    }
    double mult=maxW&&w>maxW?maxW/w:1;
    if(alpha<=0.)return w*mult;
    x-=w*mult*align;
    for(size_t k=0;k<n;k++){
        auto gl=glyphs[ids[k].id];double scale=ids[k].scale*mult;
        if(ids[k].id>=largeDigits||ids[k].id%count){
            double w=gl.w-8,h=gl.h-8;
            double x0=x+(gl.advance-w)*scale*.5,x1=x0+w*scale;
            double y0=y-h*scale*.5,y1=y0+h*scale;
            double u=gl.x+4,v=gl.y+4;
            quad(vertex({x0,y0},tint,alpha,{u,v}),vertex({x1,y0},tint,alpha,{u+w,v}),
                 vertex({x1,y1},tint,alpha,{u+w,v+h}),vertex({x0,y1},tint,alpha,{u,v+h}));
        }
        x+=gl.advance*scale+kern*mult;
    }
    return w*mult;
}
void PaintList::filmMap(V origin,V size,V at,double halfWidth,double end){
    // Put world coordinates in the two normally used for corner
    // rounding. Four vertices suffice for a live map at screen resolution.
    auto corner=[&](double u,double v){
        auto p=origin+V{u*size.x,v*size.y};
        V world{at.x+58.-65.*v,at.y+halfWidth*(1.-2.*u)};
        return vertex(p,0xffffff,1.,{},p-world,{},end,-2.);
    };
    quad(corner(0,0),corner(1,0),corner(1,1),corner(0,1));
}
void PaintList::map(V center,V half,double radius,V p,double yaw,double scale,double offset){
    auto corner=[&](double a,double b){
        V uv=mapOrigin+V{p.x,1200-p.y}+rz(pi*.5-yaw)*V{a,b-offset}/scale;
        return vertex(center+V{a,b},0xffffff,1,uv,center,half,radius,-1);
    };
    quad(corner(-half.x,-half.y),corner(half.x,-half.y),corner(half.x,half.y),corner(-half.x,half.y));
}
void PaintList::rearCamera(Rect b,double radius){
    V half{b.w*.5,b.h*.5},center{b.x+half.x,b.y+half.y};
    auto corner=[&](double u,double v){
        return vertex({b.x+u*b.w,b.y+v*b.h},0xffffff,1.,{(1.-u)*sizeX,v*sizeY},center,half,radius,-3);
    };
    quad(corner(0,0),corner(1,0),corner(1,1),corner(0,1));
}
void PaintList::radar(double x,double y,double r,V p,double angle,double scale){
    map({x,y},{r,r},r,p,angle,scale,32.);
}
}
