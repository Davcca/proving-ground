#pragma once
#include "renderer.hpp"

// These readouts are a view of one solved state. No extra contact pass,
// moving average, display history or assumptions about a flat road.
namespace pg::art {
class Pilot;
namespace tires {
enum class Page {Load,Grip,Slip,Tread,Wear,Heat,Count};
uint32_t wearColor(double meters);
enum class Status {Start,OnRoad,Air,Off};
struct Reading {
    Status status=Status::Start;
    V hub{},at{},normal=Z,forward=X,left=Y;
    V road{},shear{},sliding{};
    double spin=0,limit=0,load=0,used=0;
    explicit Reading(const Car&,int);
    bool loaded()const{return status==Status::OnRoad;}
};
struct Projection {
    V position,front,right,up;
    double lens,cx,cy,near;
    Projection(const Camera&,double width,double height);
    std::optional<V> pixel(V point)const;
};
}
struct TireView {
    bool active=false,cutaway=true;
    tires::Page page=tires::Page::Load;
    Camera camera;
    void change(int step);
    void toggle(Pilot&);
    bool showing(const Pilot&)const;
    void setup(const Pilot&,Frame&,double aspect);
    void plot(const Pilot&)const;
    void card(Pilot&)const;
    void badge(Pilot&)const;
};
}

