#pragma once
#include "directions.hpp"
#include "renderer.hpp"

namespace pg::art {
class Pilot;
enum class Key;
struct Navigator {
    struct Next {
        const char* label=nullptr;
        double distance=0.;
        std::string text(bool compact=false)const;
    };
    Next alerts[2];
    struct Trip {
        std::shared_ptr<const directions::Field> field;
        directions::Route route;
        std::vector<directions::Cue> notes;
        void trace(const Pilot&);
        bool marks=true;
        bool valid()const{return field&&route.valid();}
    } current,preview;
    bool planning=false;
    directions::Route::Fix fix;
    Camera camera;
    double arrival=-1.,next=0.,rerouted=-1.;
    int changes=0;
    bool active()const{return bool(current.field);}
    bool available(const Pilot&)const;
    void open(Pilot&);
    void key(Pilot&,Key);
    void update(Pilot&,const Camera&);
    void radar(V center,V pos,double yaw,double scale,double radius)const;
    void lines(const Pilot&)const;
    void headingCard(Pilot&)const;
};
}
