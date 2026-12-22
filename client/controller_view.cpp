#include "controller_view.hpp"
namespace pg::art {
using namespace touch;
using namespace touch::triton;
void ControllerView::route(bool usb){
    if(usb==native)return;
    native=usb;
    if(!usb){trace.clear();last=-1.;}
}
void ControllerView::sample(const Car& car,const touch::Settings& settings){
    if(native)return;
    auto& a=car.state;
    auto time=a.clock;
    if(last<0.||time<last||time-last>.05){
        pickup.clear();synth.clear();trace.clear();accents={};
        packet=time;
        for(int i=0;i<2;++i){finger[i]={};nextNote[i]=time+period*i;}
    }
    if(time==last)return;
    last=time;
    pickup.sample(car);
    auto scene=pickup.take();
    for(int i=0;i<2;++i)scene.travel[i]=finger[i].update(i?a.inputs.power:a.inputs.brake,false,time);
    scene.scale(settings);synth.feed(scene);
    if(packet<=time+1.e-10){
        std::array<Samples,block> buffer;
        synth.render(buffer.data(),block);
        SignalTrace::Packet data;
        data.read(time,stereo(buffer),synth,scene.crisp);
        uint64_t dropped=0,skipped=0;
        auto pair=accents.pair(synth,time,true,{},dropped,skipped);
        for(int i=0;i<2;++i){
            Pad cue;
            if(pair[i])cue=pair[i].cue;
            else if(!accents.waiting(i)&&time>=nextNote[i])cue=synth.takePad(i);
            else continue;
            data.side[i].pad=note(i,cue,.01*settings.percent[Pads]).length>0;
            nextNote[i]=time+4*period;
        }
        trace.add(data);
        packet+=period;
    }
    trace.now=time;
}
} // namespace pg::art
