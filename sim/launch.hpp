#pragma once
#include "crash.hpp"
namespace pg {
enum class ImpactCase { Side,HeadOn,Wall,Corner,Rear,Passenger,MPDB,AE,Count };
struct Launch {
    ImpactCase kind=ImpactCase::Side;
    double kmh=32,offset=0;
    Study study=Study::None;
    Panel ajar=Panel::Shell;
    Panel focus=Panel::Shell;
    // US test IDs map to their own rigs, separate from the Euro NCAP presets.
    static constexpr Launch measured(Study which){
        if(which==Study::Pole)return {ImpactCase::Side,32.33,0,which};
        if(which==Study::Wall)return {ImpactCase::Wall,55.77,0,which};
        if(which==Study::Mobile)return {ImpactCase::AE,61.25,0,which};
        if(which==Study::PassengerOffset||which==Study::DriverOffset)return {ImpactCase::Corner,64.4,0.,which};
        return {};
    }
    static constexpr Launch catchDoor(Panel panel,double kmh=32.){
        return {ImpactCase::Rear,kmh,0.,Study::None,panel,panel};
    }
    // Controlled panel tests share the same fixtures, contact solver
    // and fasteners as driving. The focus is just the initial camera.
    static constexpr int panelTrials=10;
    static constexpr Launch panelTrial(int slot){
        using P=Panel;
        switch(slot){
            case 1:return catchDoor(P::RightFront,24.);
            case 2:return catchDoor(P::LeftRear,55.);
            case 3:return catchDoor(P::RightRear,32.);
            case 4:return {ImpactCase::Wall,50.,0.,Study::None,P::Shell,P::Nose};
            case 5:return {ImpactCase::Corner,50.,0.,Study::None,P::Shell,P::LeftLight};
            case 6:return {ImpactCase::Rear,50.,0.,Study::None,P::Shell,P::Tail};
            case 7:return {ImpactCase::HeadOn,78.,.9,Study::None,P::Shell,P::LeftWing};
            case 8:return {ImpactCase::HeadOn,50.,.415,Study::None,P::Hood,P::Hood};
            case 9:return {ImpactCase::Rear,50.,0.,Study::None,P::Deck,P::Deck};
            default:return catchDoor(P::LeftFront);
        }
    }
    bool panels()const{return focus!=Panel::Shell;}
    int number()const{return study==Study::Pole?15629:study==Study::Wall?15620:study==Study::Mobile?15628:0;}
    bool side()const{return kind==ImpactCase::Side||kind==ImpactCase::Passenger;}
    bool mobile()const{return kind==ImpactCase::MPDB||kind==ImpactCase::AE;}
    bool small()const{return study==Study::DriverOffset||study==Study::PassengerOffset;}
    int fixture()const{return mobile()?Trolley::id:small()?(study==Study::PassengerOffset?4:5):
        post()?2:kind==ImpactCase::Wall?0:1;}
    bool post()const{return side()||kind==ImpactCase::HeadOn||kind==ImpactCase::Rear;}
    int hand()const{return isDoor(ajar)?panelSide(ajar):kind==ImpactCase::Passenger||study==Study::PassengerOffset?-1:1;}
    double reference()const{return side()?32.:kind==ImpactCase::AE?60.:50.;}
    const char* title()const;
    V target()const;
    void position(Car& car,const Setup& cfg={},double approach=.084)const;
    static constexpr Controls neutral{0,0,0,0,0,Controls::NoHold|Controls::NoTC|Controls::NoESC};
};
}
