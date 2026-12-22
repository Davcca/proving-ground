#include "launch.hpp"
namespace pg {
using K=ImpactCase;
const char* Launch::title()const{
    if(hinged(ajar))return panelName(ajar);
    if(study==Study::Mobile)return "Crabbed MDB";
    if(small())return hand()<0?"Right 25%":"Left 25%";
    constexpr const char* labels[]={"Side pole","Front pole","Full width","Offset wall","Rear pole","Right pole","MPDB","AE-MDB"};
    return labels[int(kind)];
}
V Launch::target()const{
    if(study==Study::Mobile)return {spec::base-1.586+.256+offset,.907,0};
    if(kind==K::MPDB)return {spec::nose,.5+offset,0};
    if(kind==K::AE)return {1.345-.250+offset,.907,0};
    auto& o=site().objects[fixture()];
    if(small())return {o.center.x-o.half.x,start(hand()<0?Location::EdgeRight:Location::EdgeLeft).p.y,0};
    return post()?o.center.flat():V{o.center.x-o.half.x,kind==K::Wall?310.:270.,0};
}
void Launch::position(Car& car,const Setup& cfg,double approach)const{
    car.spec=cfg;
    // Tare, test mass and longitudinal CG come from the individual US
    // records. Positions and splits of payload and instrumentation are
    // estimates. The same panel network runs for every configuration.
    if(study!=Study::None){
        car.spec={};
        if(study==Study::Pole)car.spec.load={51.,0.,65.,{.031,0,.543},study};
        if(study==Study::Wall)car.spec.load={78.,51.,79.,{.124,0,.543},study};
        if(study==Study::Mobile)car.spec.load={73.,0.,120.,{.364,.164,.644},study};
        if(instrumented(study))car.spec.road.air=study==Study::Pole?32.:study==Study::Wall?28.:30.;
        // The small-overlap data give a payload interval, no measured CG.
        // Use the ordinary long-range car and the RWD tare proxy, with
        // the extra equipment centred across the back row.
        if(study==Study::PassengerOffset)car.spec.load={78.,78.,78.,{.32,0,.61},study};
        if(study==Study::DriverOffset)car.spec.load={78.,0.,72.,{.32,0,.61},study};
    }
    car.sprung=ledger(car.spec.load);
    car.spec.road.layout=Fixture::Site;car.spec.carrier={};
    double speed=clamp(kmh,1.,200.)/3.6;
    V pole=target();
    if(isDoor(ajar)){
        // A reverse pass outside the closed silhouette. Find the first
        // possible contact on the actual swung door, including the lip.
        // Changing the aim can miss the edge altogether.
        car.place({},0,-speed);
        unlatch(car,ajar,.982);
        auto& aperture=car.state.shell.impactFrame.parts[int(ajar)];
        Pose open=aperture.relative(car.frame());
        double radius=site().objects[2].half.x+.0075;
        double across=(1.552+offset)*hand();
        double lead=10.;
        for(auto& q:frameDef().parts[int(ajar)].outline){
            V p=open*q.at;
            double y=p.y-across;
            if(abs(y)<radius)lead=min(lead,p.x-sqrt(sq(radius)-sq(y)));
        }
        if(lead==10.)lead=(open*aperture.center).x;
        car.place(pole-X*(lead-speed*approach)-Y*across,0.,-speed);
        unlatch(car,ajar,.982);
        return;
    }
    if(mobile()){
        car.spec.road.layout=Fixture::Level;
        bool frontal=kind==K::MPDB;
        car.place(frontal?-X*(speed*approach):V{},0,frontal?speed:0);
        car.state.trolley.start(frontal?TrolleyType::Progressive:
            study==Study::Mobile?TrolleyType::Crab:TrolleyType::Side,pole,speed,approach);
        return;
    }
    if(side()){
        // Carrier velocity line passes through the modelled driver head
        // centre. Its lateral/axial location is a seating assumption.
        V head={1.285+offset,.375*hand()};
        V dir=heading(hand()*75*deg);
        // US IMPPNT is the point on the skin ahead of the CG, not a
        // distance from the driver's head. Set x at nominal skin contact.
        if(study==Study::Pole)head={spec::base-1.565+.355+offset,.913+site().objects[2].half.x};
        car.spec.carrier=dir*speed;
        double run=(.913+site().objects[2].half.x-abs(head.y))/abs(dir.y);
        car.place(pole-head-dir*(run+speed*approach),0);
        auto& a=car.state;
        a.v=car.spec.carrier;a.pathSpeed=a.v.x;a.latSpeed=a.v.y;
    }else{
        double radius=post()?site().objects[2].half.x:0;
        bool rear=kind==K::Rear;
        double distance=(rear?spec::tail:spec::nose)+(rear?-1:1)*(radius+speed*approach);
        car.place(pole-X*distance-Y*offset,0,(rear?-1:1)*speed);
        if(ajar==Panel::Hood)unlatch(car,ajar,lids::frontLimit);
        if(ajar==Panel::Deck)unlatch(car,ajar,lids::rearLimit);
    }
}
}
