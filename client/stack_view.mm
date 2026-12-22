#include "stack_view.hpp"
#include "draw.hpp"

namespace pg::art::stackView {
using namespace ui;
namespace {
const Object& post(int index){return site().objects[site().bundles[index]];}
double towardAisle(int index){
    if(!bundles::backed(index))return -1.;
    return (index-bundles::openPosts)%2?-1.:1.;
}
}
int target(const Car& car){
    const auto& road=car.spec.road;
    if(!archOpen(road)||road.track.enabled)return -1;
    auto& bank=car.state.bundles;
    Pose f=car.frame();
    V nose=f*V{spec::nose,0.,.51};
    // Reject the rest of the two-kilometre site before looking up posts.
    if(!((nose.x>839&&nose.x<961&&abs(nose.y-95.)<22.)||
         (nose.x>1600&&nose.x<1885&&abs(nose.y-171.)<40.)))return -1;
    int index=-1;
    double best=1.e6;
    for(int k=0;k<bundles::count;k++){
        auto& o=post(k);
        V local=f.local(o.center);
        double d=norm2((nose-o.center).flat());
        bool struck=bank.touched&(1u<<k);
        if(struck){
            if(d>sq(15.))continue;
        }else{
            // A clean pass between the two stacks should leave the
            // main view alone. Open the inset on an approach to a post.
            if(d>sq(10.)||abs(local.y)>1.5||local.x<1.6)continue;
        }
        if(d<best){best=d;index=k;}
    }
    return index;
}
std::optional<SpotView> inset(const Pilot& p,bool replay){
    if(!replay&&(p.screen!=Screen::Drive||p.game.mode!=Mode::Free||p.game.blind()))return {};
    int k=target(p.game.shown());
    if(k<0)return {};
    const auto& o=post(k);
    V at=o.center-X*.57;
    Camera cam{at+V{-.84,towardAisle(k)*4.77,1.42},at,Z,31.};
    cam.raise=.027;cam.view=5;
    double w=clamp(p.width*.294,365.,511.),h=.546*w;
    double y=!replay&&p.config.video.monitor?200.:103.;
    return SpotView{cam,{(p.width-w-42.)/p.width,y/p.height,w/p.width,h/p.height},k};
}
Camera compare(int k,double aspect,double raise,const TracePlot& trace){
    // Use one physical origin on both sides. A difference in rebound
    // should stay visible when the vehicles leave the stack.
    V focus=post(k).center-X*1.02;
    double pitch=clamp(trace.pitch+.119,-.09,1.39);
    V dir=heading(towardAisle(k)*1.664+trace.yaw-1.04)*cos(pitch)+Z*sin(pitch);
    Camera c{focus+dir*max(2.4,max(6.7,13.2/aspect)*trace.distance),focus,Z,40.5};
    c.view=3;c.raise=raise;
    return c;
}
void label(const Car& car,int index,double x,double y,double w,double h){
    auto& stack=car.state.bundles.stacks[index];
    const RGB base=0x0b1216,dim=0x8c999d;
    auto name=yielding(car.spec.road)?"TIRE STACK":"FIXED POST";
    rect(x+w-126,y+10,116,23,base,.87,4.);
    text(name,x+w-68,y+21.5,12.4,white,Bold,.5,1.1);
    // Current offset and travel memory from base to top. Each white
    // notch remains at the measured maximum after the belt settles.
    double mid=y+h*.52;
    rect(x+w-109,mid-41,99,82,base,.84,5.);
    for(int i=0;i<bundles::layers;i++){
        double l=x+w-85,b=mid+14.*(2-i);
        text(fmt("%d",i+1),l-12,b,12.,white,Digits,.5);
        rect(l,b-3.,65.,6.,dim,.32,1.);
        double now=norm(stack.belts[i].at)/bundles::limit;
        if(now>0.)rect(l,b-3.,65.*now,6.,ice,1.,1.);
        double maxX=l+65.*stack.travel[i]/bundles::limit;
        if(stack.travel[i]>.0001)rect(maxX-1.,b-4.,2.,8.,white);
    }
    rect(x+10,y+h-36,w-20,26,base,.88,4.);
    text(fmt("Peak shift   %.0f mm",stack.peak*1000.),x+21,y+h-23,14.4,white,Medium);
    text(fmt("Net work   %.2f kJ",stack.work*.001),x+w-21,y+h-23,14.4,ice,Medium,1);
}
}

