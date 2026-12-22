#pragma once
#include "game.hpp"
#include "timber.hpp"
#include <stdexcept>
namespace pg::alpine::test {
// Isolate the time base with known continuous observations. The separate
// rival-tour executable exercises real 500 Hz recordings and landings.
struct Survey {
    Game& g;
    bool trail=false,down=false;
    Weather sky=Weather::Clear;
    Trip& clock()const{return trail?g.gravel:g.summit;}
    Log& book()const{return trail?g.forest:g.mountains;}
    Race& race()const{return trail?g.dirt:g.tarmac;}
    const PB& pb()const{return book().best[id()];}
    int id()const{return board(sky,down);}
    double length()const{return trail?timber::distance():distance();}
    Location start()const{return trail?Location::Timber:Location::NorthPass;}
    void reset(){
        g.setup.road.weather=sky;
        g.restart(Mode::Free,start());
    }
    void advance(double m,double v,double side=0.,double energy=3.){
        double way=down?-1.:1.;
        double s=(trail?timber::line(0,down):line(0,down))+way*m;
        auto p=trail?timber::road().at(s):pass().at(s);
        auto& c=g.car;
        auto& x=c.state;
        x.body.r=ortho(p.dir*way,left(p.dir)*way);
        x.body.p=p.at+left(p.dir)*side+x.body.r*c.sprung.center;
        x.clock+=spec::tick;x.v=x.body.r.a*v;
        x.ev.soc=.65-energy*m/length()*3.6e6/spec::capacity;
        auto phase=std::fmod(m+400.,400.);
        x.inputs.power=phase<210.?.72:0.;
        x.inputs.brake=phase>=230.&&phase<300.?.4:0.;
        x.ev.regen=phase>=300.&&phase<340.?1940.:0.;
        for(int i=0;i<4;i++){
            auto& w=x.wheels[i];w.angle=.18*std::sin(m*.005);
            w.phase=wrap((i+1.)*m/.337);
        }
        race().update(c,clock(),book(),trail,g.data);
    }
    void complete(double v,double energy=3.){
        reset();
        for(int i=0;i<=450001;i++){
            advance(-.0313+v*i*spec::tick,v,0.,energy);
            if(clock().finished())return;
            if(clock().active()&&!clock().running())break;
        }
        throw std::runtime_error("Missed end gate");
    }
};
} // namespace pg::alpine::test
