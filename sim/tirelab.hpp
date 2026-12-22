#pragma once
#include "game.hpp"
namespace pg::rubber {
// Automation uses only real driver inputs. The same setup, location,
// speed and temporary weather are available for the player's own run.
struct Exercise {
    const char* name;
    const char* note;
    Compound reference;
    Surface surface;
    Weather sky;
    Location place;
    int entry,steps;
    int fault=0;
    bool lock=false;
    bool climb()const{return entry==0;}
    void stage(Game& g,bool player=false)const{
        g.restart(Mode::Free,place,entry>0,entry,97,0,{},0,{},sky);
        if(player)g.tireFault=fault;
    }
    Driver drive(int i)const{
        Driver d{};d.analog=true;
        if(lock){
            if(i<2900)d.brake=1.;
            else if(i>=3100)d.power=.52;
        }else if(climb())d.power=1.;
        else if(i>=(fault?1750:500))d.brake=1.;
        return d;
    }
    TireSet versus(TireSet chosen)const{
        return chosen==TireSet{}?TireSet::all(reference):TireSet{};
    }
};
inline constexpr Exercise trials[]={
    {"Ice climb","Full power up the 20% grade. Watch the speed at the crest.",Compound::Studded,Surface::Ice,Weather::Clear,Location::IceGrade,0,9800},
    {"Ice stop","Brake on the frozen straight. Compare lockup and ABS activity.",Compound::Winter,Surface::Ice,Weather::Frost,Location::Straight,40,13000},
    {"Snow stop","Try the same snow with worn grooves. Follow each axle.",Compound::Winter,Surface::Snow,Weather::Snow,Location::Straight,60,9000},
    {"Shale climb","Launch on loose shale. See which axle spins first.",Compound::Trail,Surface::Gravel,Weather::Clear,Location::ShaleGrade,0,5100},
    {"Standing water","Follow grip through the puddles. Shallow grooves drain less water.",Compound::Track,Surface::Water,Weather::Downpour,Location::Straight,100,7500},
    {"Dry stop","Change the starting temperature and repeat on dry asphalt.",Compound::Track,Surface::Dry,Weather::Clear,Location::Straight,100,4250},
    {"Lockup","Brake from 155 km/h. Listen for a flat spot as you pull away.",Compound::Road,Surface::Dry,Weather::Clear,Location::Straight,155,4700,0,true},
    {"Front leak","Front right tire deflates rapidly after 1.5 s.",Compound::Road,Surface::Dry,Weather::Clear,Location::Straight,100,5300,2},
    {"Rear leak","Rear right tire deflates rapidly after 1.5 s.",Compound::Road,Surface::Dry,Weather::Clear,Location::Straight,100,5300,4}
};
inline constexpr int lockup=std::size(trials)-3,frontLeak=lockup+1,rearLeak=frontLeak+1;
static_assert(trials[lockup].lock&&trials[frontLeak].fault==2&&trials[rearLeak].fault==4);
} // namespace pg::rubber
