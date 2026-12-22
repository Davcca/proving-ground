#pragma once
#include "renderer.hpp"
namespace pg::art::ui {
struct PaintList {
    struct Glyph {float x=0,y=0,w=0,h=0,advance=0;};
    std::array<Glyph,970> glyphs;
    std::vector<InkVertex> triangles;
    double width=0,height=0;
    bool ready=false;
    Bitmap rasterize(const std::function<void()>& paintMap);
    void upload(Renderer& r,const Bitmap& sheet);
    void begin(double w,double h);
    void box(double x,double y,double w,double h,RGB tint,double alpha,double radius=0,double edge=0);
    void gradient(double x,double y,double w,double h,RGB a,RGB b,double opA,double opB,bool vertical);
    void poly(const std::vector<V>& points,RGB tint,double alpha);
    void lines(const std::vector<V>& points,RGB tint,double width,double alpha,bool close);
    double label(const std::string&,double x,double y,double size,RGB tint,int face,double align,double kern,double alpha,double maxW);
    void filmMap(V origin,V size,V at,double halfWidth,double end);
    void map(V center,V half,double radius,V origin,double yaw,double scale,double offset);
    void rearCamera(Rect box,double radius);
    void radar(double x,double y,double r,V p,double angle,double scale);
    void submit(Renderer& r,bool onCanvas=false);
private:
    InkVertex vertex(V point,RGB tint,double alpha,V uv={-1,-1},V center={},V half={},double radius=0,double edge=0);
    void quad(InkVertex a,InkVertex b,InkVertex c,InkVertex d);
};
inline thread_local PaintList* stream=nullptr;
// Bitmap text keeps native shaping and hit boxes. Large fades can be
// drawn directly under that bitmap by the same pipeline as the HUD.
struct MenuLayer {
    static inline thread_local PaintList* base=nullptr;
    PaintList* previous=base;
    MenuLayer(PaintList& ink,double w,double h){
        ink.width=w;ink.height=h;ink.triangles.clear();base=&ink;
    }
    ~MenuLayer(){base=previous;}
};
struct Background {
    PaintList* previous=stream;
    Background(){if(MenuLayer::base)stream=MenuLayer::base;}
    ~Background(){stream=previous;}
};
}

