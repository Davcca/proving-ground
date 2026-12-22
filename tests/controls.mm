// Deliberately keep this separate from the renderer and from the physical Puck.
// Run the real input, fixed-step and replay paths against timestamped USB reports.
#include "pilot.hpp"
#include "driveclock.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using touch::triton::Axes;
using touch::triton::History;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
constexpr double epoch=40000.;
Axes sample(int timeMS){
    // Report phase is offset 1 ms from the 2 ms solver clock.
    int ms=1+int(std::floor((timeMS-1)/4.))*4;
    int x=0,rt=0,lt=0;
    if(ms>=101&&ms<113){x=-32768;rt=32767;}
    if(ms>=121&&ms<133){x=32767;lt=32767;}
    if(ms>=201&&ms<501){x=-32768;rt=32767;lt=1047;}
    if(ms>=501&&ms<805){
        int n=(ms-501)/4;
        x=-32768+862*n;rt=32767-396*n;lt=421*n;
    }
    if(ms>=805&&ms<1301){x=32767;rt=32767;}
    // Approach the hard stops over multiple USB reports inside one
    // display interval. Never extend the final full-scale value back
    // through the nearby part of the ramp.
    if(ms>=905&&ms<1033){
        int n=(ms-905)/4;
        int a=std::min(n%16,15-n%16);
        x=(n<16?1:-1)*(30800+281*a+(n>=16&&a==7));
        rt=32767-266*(7-a);lt=(n>=16?32767-132*(7-a):3884);
    }
    if(ms>=1301&&ms<1529){x=27421;lt=20471;rt=291;}
    if(ms>=1529&&ms<1701){x=-15244;rt=11545;}
    if(ms>=1701&&ms<1837)lt=32767;
    std::array<uint8_t,54> r{0x42};
    for(auto [i,v]:{std::pair{6,lt},{8,rt},{10,x}}){
        auto bits=uint16_t(v);r[i]=uint8_t(bits);r[i+1]=uint8_t(bits>>8);
    }
    Axes a;require(a.read(r),"invalid report");
    require(a.stick==-x/(x<0?32768.:32767.)&&a.gas==rt/32767.&&a.brake==lt/32767.,"USB axis mismatch");
    return a;
}
Driver controls(Axes a){return {a.stick,a.gas,a.brake,0.,true};}
constexpr int steps=1000;
double centered(double x){
    return abs(x)<=.003?0.:(x-pg::sign(x)*.003)/.997;
}
Axes input(int ms,bool center){
    auto axis=sample(ms);
    if(center)axis.stick=centered(axis.stick);
    return axis;
}
uint64_t reference(bool center){
    auto g=std::make_unique<Game>();
    g->restart(Mode::Free,Location::Straight,true);
    g->flags=Controls::Raw;
    for(int k=1;k<=steps;k++)g->tick(controls(input(2*k,center)));
    return g->car.hash();
}
void exercise(std::ostream& out,uint64_t expected,int hz,bool stall,bool center,bool pulses){
    auto p=std::make_unique<Pilot>();
    p->gamepad=true;
    p->launch(Mode::Free,Location::Straight,true);
    p->game.flags=Controls::Raw;
    p->config.steamAxes=center?0:1;
    int x=-3,queued=0;
    DriveClock clock{epoch,epoch};
    std::vector<std::pair<double,bool>> callbacks;
    for(int n=1;n<=hz*2;n++){
        callbacks.emplace_back(double(n)/hz,true);
    }
    if(pulses)for(int n=1;n<500;n++){
        // Timer delivery can overlap a draw or arrive a little late.
        double skew=.0007*(1.+std::sin(n*1.087));
        callbacks.emplace_back(DriveClock::period*n+skew,false);
    }
    std::sort(callbacks.begin(),callbacks.end());
    for(auto [now,draw]:callbacks){
        if(stall&&now>.5&&now<.8)continue;
        if(!draw&&!clock.heartbeat(epoch+now))continue;
        int ms=int(1000*now+1.e-7);
        while(x<=ms){
            auto a=sample(x);
            p->device=controls(input(x,center));
            p->axes.add(epoch+x*.001,a,centered(a.stick));
            x+=4;
        }
        p->axes.readAt=epoch+now;
        p->tick(clock.consume(epoch+now),pulses);
        if(draw&&(!pulses||!clock.defer(epoch+now,p->commands.size())))p->dt=clock.draw(epoch+now);
        queued=std::max(queued,int(p->commands.size()));
    }
    if(stall)require(queued>=30,"stall did not exercise the pending input queue");
    for(int i=0;i<50&&!p->commands.empty();i++)p->tick(0.);
    auto& r=p->game.run;
    require(r.size()==steps&&p->commands.empty(),"wrong number of ticks");
    auto c=std::make_unique<Car>();r.seek(*c,0);
    int left=0,right=0,matched=0;
    for(int k=0;k<steps;k++){
        r.play(*c,k);
        auto u=c->state.inputs;
        auto a=input(2*(k+1),center);
        if(u.steer==a.stick&&u.power==a.gas&&u.brake==a.brake)matched++;
        if(k<80){
            left+=u.steer==1.&&u.power==1.;
            right+=u.steer==-1.&&u.brake==1.;
        }
    }
    bool replay=r.verify()==-1&&c->hash()==expected&&p->game.car.hash()==expected;
    out<<"| "<<(center?"Centered":"Raw")<<" | "<<(pulses?"4 ms":"Draw")<<" | "<<hz<<" | "<<(stall?300:0)<<" | "<<left*2<<" | "<<right*2<<" | "
       <<matched<<" | "<<(replay?"Match":"Mismatch")<<" |\n";
    require(left==6&&right==6,"short input lost or stretched");
    require(matched==steps,"timestamp error in recorded input");
    require(replay,"replay state diverged from direct 500 Hz drive");
}
void history(){
    DriveClock clock;
    require(clock.consume(4.)==0&&clock.draw(4.)==0,"first draw receives no invented time");
    require(clock.heartbeat(4.004)&&!clock.heartbeat(4.0002)&&!clock.heartbeat(4.12),"timer guard");
    require(abs(clock.consume(4.004)-.004)<1.e-10&&abs(clock.consume(4.017)-.013)<1.e-10,
            "elapsed time crosses only one callback");
    require(clock.defer(4.017,3)&&!clock.defer(4.017,0)&&!clock.defer(4.024,3),"recovery interval");
    require(abs(clock.draw(4.024)-.024)<1.e-10,"independent camera clock");
    History h;
    h.readAt=epoch;
    require(!h.at(0.),"empty");
    for(int i=0;i<525;i++)h.add(epoch+.004*i,{.9,.55,.44},i);
    h.readAt=epoch+524*.004;
    require(h.size==History::capacity&&h.at(.013)&&h.at(.013)->centered==520,"ring wrap");
    require(!h.at(1.025),"read past beginning");
    h.add(h.readAt-.0001,{},0.);
    require(h.at(0.)->centered==524,"late report displaced a newer input");
    h.readAt+=.036;
    require(!h.at(0.),"stale input");
    h.readAt+=.1;h.add(h.readAt,{},1.);
    require(h.size==1&&!h.at(.001),"history leaked across reconnect");
    auto p=std::make_unique<Pilot>();p->gamepad=true;
    p->launch(Mode::Free,Location::Straight,true);
    p->device={1.,1.,.17,0.,true};
    p->axes.add(epoch,{.962,.991,.411},.951);
    p->axes.add(epoch+.004,{.007,.5,.6},0.);
    p->axes.readAt=epoch+.006;
    auto early=p->read(.008);
    require(!early.steer&&!early.power&&!early.brake,"borrowed future input on connection");
    auto d=p->read(.004);
    require(d.steer==.951&&d.power==.991&&d.brake==.411,"current input changed an earlier near-stop sample");
    d=p->read(.001);
    require(!d.steer&&d.power==.5&&d.brake==.6,"center");
    p->config.steamAxes=1;
    require(p->read().steer==.007,"present tick did not use latest raw report");
    d=p->read(.004);
    require(d.steer==.962&&d.power==.991&&d.brake==.411,"raw override");
    p->key(Key::D);p->key(Key::W);
    d=p->read(.004);
    require(d.keysSteer&&d.steer==-1.&&d.power==1.&&d.brake==.411,"keyboard and controller");
    p->key(Key::D,false);p->key(Key::W,false);
    p->config.steamAxes=2;
    require(p->read(.004).brake==.17,"macOS bypass");
    p->config.steamAxes=0;p->wheel=true;
    require(p->read(.004).brake==.17,"wheel bypass");
    p->wheel=false;
    p->axes.add(epoch+.008,{.962,.991,.411},.951);
    p->axes.add(epoch+.012,{.963,.992,.48},.952);
    p->axes.readAt=epoch+.014;
    d=p->read();
    require(d.steer==1.&&d.power==1.&&d.brake==.48,"current short stick and pedal stops");
    d=p->read(.004);
    require(d.steer==1.&&d.power==1.&&d.brake==.411,"matching short stop with electrical variation");
    p->axes.add(epoch+.016,{1.,1.,.51},1.);
    p->axes.readAt=epoch+.018;
    d=p->read(.004);
    require(d.steer==.952&&d.power==.992&&d.brake==.48,"full travel extended backwards through a ramp");
    p->tick(.3);
    require(!p->commands.empty(),"backlog");
    p->focus(false);
    require(p->screen==Screen::Pause&&p->commands.empty()&&!p->axes.readAt,"stale input after focus loss");
    p->focus(true);p->back();
    p->device={};p->tick(.01);
    require(p->game.car.state.inputs.power==0.,"stale throttle on resume");
}
}
int main(int argc,char** argv){
    @autoreleasepool {
        try{
            fs::path dir=argc>1?argv[1]:"runs/controls";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Controller timing and replay\n\n"
               <<"Synthetic 250 Hz Steam Controller reports enter the real game and recording path. Each run starts with a rolling car and two 12 ms full-travel inputs. The first pairs left lock with throttle and the second pairs right lock with braking. The remaining inputs include a ramp across center, pedal overlap and both stops. Each tick is checked against an independent 500 Hz drive. A 300 ms gap tests the pending input queue.\n\n"
               <<"Draw runs service inputs on display callbacks alone. The 4 ms runs add the game's between-draw callbacks with 0–1.4 ms delivery jitter. All callbacks stop during a stall.\n\n"
               <<"| Axis source | Updates | Display Hz | Long frame ms | Left and RT ms | Right and LT ms | Exact ticks of 1000 | Final state |\n"
               <<"|---|---|---:|---:|---:|---:|---:|---|\n";
            history();
            for(bool center:{false,true}){
                auto expected=reference(center);
                for(bool pulses:{false,true})for(auto hz:{30,60,90,120,240,500})for(bool stall:{false,true})
                    exercise(out,expected,hz,stall,center,pulses);
            }
            out<<"\nAlso checked neutral correction, short stops, the raw and macOS paths, keyboard override, wheel selection, stale input, reconnection, focus loss and resume.\n\n**PASS**\n";
            require(bool(out),"report write failed");
            std::cout<<"Input sampling, replay and reset passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
