#include "gust.hpp"
#include "sound.hpp"
#include "soil_feel.hpp"
#include "weather.hpp"
#include <bit>
namespace pg::audio {
Mix measure(const Car& car,bool cabin,double volume,double rate){
    using M=Mix;
    auto& a=car.state;auto& ev=a.ev;Mix p;
    double v=norm(a.v);
    p[M::Rate]=rate;p[M::Master]=sat(volume);p[M::Cabin]=cabin;p[M::Velocity]=v;
    p[M::Wind]=sat(norm(a.v-car.spec.road.wind-gust::local(car.spec.road.track,a.body.p))/51.);
    const auto& road=car.spec.road.track;
    if(road.enabled&&road.windy())for(int i=0;i<builder::count;++i){
        int n=road.bays[i].air();
        if(!n)continue;
        V offset=gust::position(i,n>0?1:-1)-a.body.p;
        // A wide source stays to one side as the listener passes it.
        // Taper its range before reaching the adjacent test station.
        offset.x-=clamp(offset.x,-4.8,4.8);
        double d=norm2(offset);
        if(d>1600.)continue;
        double approach=dot(a.v,unit(offset));
        double hz=abs(n)*gust::revolutions*gust::blades;
        p[M::FanLevel+i]=(.20+.80*abs(n)/builder::Bay::winds)*smooth(1600.,576.,d)/(1.+.024*d);
        p[M::FanHz+i]=hz*clamp(1.+approach/343.,.72,1.28);
        p[M::FanPan+i]=clamp(dot(a.body.r.b,offset)*.86/sqrt(d+3.),-.9,.9);
    }
    // Each running belt is a source in the pit. The drive stays
    // audible as the car pulls away and the rig coasts down. Use the
    // nearest dominant source per corner on the multi-rig brake lane.
    for(auto bits=a.drums.active;bits;bits&=bits-1){
        int id=std::countr_zero(bits),k=id%4;
        double speed=abs(a.drums.rotors[id].speed);
        double x=builder::begin+(id/4+.5)*builder::length;
        V offset=V{x+(front(k)?3.14:-3.14),builder::center+side(k)*.79,0.}-a.body.p;
        double distance2=norm2(offset);
        if(distance2>900.)continue;
        double gain=smooth(.15,2.4,speed)*(.32+.68*sat(speed/48.))*smooth(900.,400.,distance2)/(1.+.037*distance2);
        if(gain<=p[M::RollerFL+k])continue;
        p[M::RollerFL+k]=gain;
        p[M::RateFL+k]=speed*clamp(1.+dot(a.v,unit(offset))/343.,.72,1.28);
        p[M::PanFL+k]=clamp(dot(a.body.r.b,offset)*.74,-.87,.87);
    }
    auto sky=car.spec.road.weather;
    if(sky==Weather::Rain||sky==Weather::Downpour||sky==Weather::Snow){
        auto stroke=weather::wipers(sky,a.clock);
        double speed=abs(stroke.speed()),x=stroke.position();
        double gain=sky==Weather::Snow?.52:1.;
        p[M::Rain]=sky==Weather::Downpour?1.f:sky==Weather::Rain?.47f:0.f;
        // The driver blade sweeps from the passenger side and parks
        // again below the sight line. Follow it across the two channels.
        p[M::StrokeL]=gain*speed*(.35+.65*x);
        p[M::StrokeR]=gain*speed*(.88-.53*x);
        double back=std::abs(stroke.elapsed-stroke.duration*.5);
        double park=std::abs(stroke.elapsed-stroke.duration);
        p[M::BladeSeat]=gain*(.66*std::exp(-49.*back)+std::exp(-68.*park));
    }
    p[M::Reverse]=a.inputs.gear<0&&!ev.cut?1.-smooth(5.,10.,v):0.;
    p[M::Impact]=sqrt(sat((a.shell.impact-2800.)/360000.));
    p[M::Metal]=sat(a.shell.noise/435000.);
    const auto& f=a.shell.impactFrame;
    if(f.airbags){
        double last=max({f.frontAt,f.curtainsAt,f.seatsAt});
        if(a.clock>=last)p[M::Inflator]=std::exp(-min(100.,(a.clock-last)*27.));
    }
    if(f.hit()){
        double span=max(0.,a.clock-f.lastTime);
        double speed=max(.08,sqrt(sat(f.episodeSpeed/15.)));
        p[M::Crush]=sqrt(sat(f.load/505000.));
        p[M::Ringing]=sat(f.peakLoad/380000.)*std::exp(-span*15.)*(.46+.54*speed);
        p[M::Pan]=clamp(f.episodeAt.y*1.05,-.92,.92);
        for(auto& e:f.debris){
            if(e.type==Fragment::None||e.type==Fragment::Paint)continue;
            double t=a.clock-e.time;
            if(t<0||t>1.)continue;
            bool glass=e.type==Fragment::Glazing||e.type==Fragment::Headlight||
                       e.type==Fragment::TailLight||e.type==Fragment::Window||e.type==Fragment::Mirror;
            double amp=.34+.66*e.severity;
            p[glass?M::Brittle:M::Clips]+=amp*std::exp(-t*(glass?24.:17.));
            // Sparse delayed rattles follow the free-fall time of the
            // source, independently of position or playback direction.
            double vz=V(e.velocity).z*.43;
            double travel=(vz+sqrt(sq(vz)+2.*gravity*max(.015,e.at.z-a.soil.height(car.spec.road,e.at))))/gravity;
            p[M::Clips]+=.126*amp*std::exp(-13.*abs(t-travel));
        }
        p[M::Brittle]=sat(p[M::Brittle]);p[M::Clips]=sat(p[M::Clips]);
    }
    for(int j=1;j<=4;j++){
        auto& door=f.parts[j];
        if(door.moving){
            int lane=M::VentL+(j-1)%2;
            p[lane]=max(double(p[lane]),door.free?1.:smooth(.01,.94,abs(door.angle)));
        }
    }
    for(int j=0;j<2;j++){
        const auto& m=ev.motor[j];
        p[M::FrontHz+j]=abs(m.shaft)/(2*pi);
        p[M::FrontLoad+j]=(m.torque*m.shaft<0.?-1.:1.)*sat(abs(m.torque)/(j?326.:239.));
    }
    double maxSlip[2]{};
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        if(w.detached)continue;
        int n=i%2;
        if(w.tire.leak>0.){
            // A stopped car can still vent.
            double out=sqrt(sat(w.tire.outflow()/.098))*smooth(1.,57.,w.tire.kPa);
            p[M::AirL+n]=sat(p[M::AirL+n]+out);
        }
        p[M::ThumpL+n]=max(double(p[M::ThumpL+n]),sat(max(w.impact/21000.,(abs(w.dq)-.45)/3.2)));
        if(w.load<1.)continue;
        p[M::ABS]=max(double(p[M::ABS]),sat(1.-w.brake.absScale)*smooth(.02,.2,a.inputs.brake)*smooth(0.,3.,v));
        rolling::Pattern pattern(w);
        p[M::RowsFL+i]=pattern.hz;
        p[M::PinsFL+i]=pattern.metal;
        p[M::LugsFL+i]=pattern.rubber;
        // These are velocities relative to the contact at force evaluation.
        // They also work on moving belts, during wheelspin and in reverse.
        double along=max(1.25,abs(w.surfaceSpeed))*w.slip;
        double slip=sqrt(sq(along)+sq(w.sideSpeed));
        double travel=sqrt(sq(w.surfaceSpeed)+sq(w.sideSpeed));
        double speed=max(travel,.55*abs(w.surfaceSpeed+along));
        double load=min(1.33,sqrt(w.load/spec::curbN));
        double rolling=load*smooth(.06,1.52,speed);
        double work=smooth(420.,5300.,w.slipPower)*smooth(.55,4.,slip)*smooth(65.,910.,w.load);
        maxSlip[n]=max(maxSlip[n],slip*sat(load));
        p[M::TravelL+n]=max(double(p[M::TravelL+n]),min(70.,speed));
        double use=w.grip>1.?sqrt(sq(w.fx)+sq(w.fy))/w.grip:0.;
        double edge=smooth(.68,.95,use)*smooth(.19,1.3,abs(w.sideSpeed))*
                    smooth(620.,3900.,w.load)*(1.-.78*work);
        p[M::EdgeL+n]=max(double(p[M::EdgeL+n]),edge);
        p[M::Grinding]+=.25*rolling*sat((w.damage.rub+w.damage.drag)/150.);
        SoilFeel imprint(a,i);
        double skid=0.;
        // Weight shoulders and centre separately. On a painted line or a
        // puddle edge the loudest strip must not switch the whole tire.
        for(const auto& b:w.tire.band){
            if(b.load<=0.)continue;
            double share=b.load/w.load;
            double move=.5*rolling*share;
            double scuff=.5*work*(w.slipPower>0.?b.slipW/w.slipPower:share);
            double loose=move*(.25+.75*sat(speed/15.))*imprint.grains;
            double body=move*(.18+.82*sat(speed/34.));
            const auto& mat=material(b.surface);
            switch(b.surface){
                case Surface::Snow:
                    p[M::PowderL+n]+=loose;p[M::SnowSlipL+n]+=scuff;body*=.39;break;
                case Surface::Mud:
                    p[M::MudL+n]+=loose;p[M::MudSlipL+n]+=scuff;body*=.61;break;
                case Surface::Gravel:
                    p[M::LooseL+n]+=loose;p[M::ShaleL+n]+=scuff;body*=1.13;break;
                case Surface::Grass:
                    p[M::GrassL+n]+=loose;p[M::GrassSlipL+n]+=scuff;body*=.78;break;
                case Surface::Ice:
                    p[M::IceL+n]+=move*sat(speed/22.);p[M::FrostL+n]+=scuff;body*=.55;break;
                default:{
                    double surface=move*(.13+.87*sat(speed/29.));
                    if(b.surface==Surface::Cobbles)p[M::HardL+n]+=loose;
                    else if(b.surface==Surface::Rock)p[M::StoneL+n]+=loose;
                    else p[M::PavedL+n]+=surface*(.42+.58*sat(mat.rough/.00032));
                    skid+=work*(1.-.67*mat.wet)*share;
                    double depth=b.waterMM();
                    double film=.16*sat(w.tire.water);
                    double water=mat.wet*(1.+.55*sat((depth-.8)/4.));
                    p[M::WetL+n]+=move*max(water,film)*sat(speed/25.);
                    if(b.surface==Surface::Water)
                        p[M::PoolL+n]+=move*sat((depth-1.6)/5.4)*sat(speed/22.);
                    break;
                }
            }
            p[M::RollL+n]+=body;
        }
        p[M::LeftSkid+n]=max(double(p[M::LeftSkid+n]),skid);
    }
    if(a.soil.touched)p.addCompaction(a);
    for(int j=0;j<2;j++)p[M::SlipPitchL+j]=clamp(525.+151.*std::log1p(maxSlip[j])+j*17.,490.,1490.);
    if(const auto& strike=a.latestMarker();strike.strikes&&a.clock-strike.when<.06){
        double level=std::sqrt(sat(strike.impulse/52.))*std::exp(-62.*(a.clock-strike.when));
        for(int i:{0,1})p[M::ThumpL+i]=max(double(p[M::ThumpL+i]),level*smooth(-.68,.37,side(i)*strike.side));
    }
    return p;
}
std::array<float,2> Synth::peaks(){
    return std::bit_cast<std::array<float,2>>(meter.exchange(0,std::memory_order_acquire));
}
void Synth::publish(const Mix& m,Mixer balance,bool monitor){
    levels.store(balance.pack()|(monitor?monitorBit:0),std::memory_order_relaxed);
    for(int i=0;i<Mix::Count;i++)inbox[i].store(m[i],std::memory_order_relaxed);
    if(m[Mix::Master]<=0.){
        if(sending){
            for(auto& edge:edges)edge.store(0,std::memory_order_relaxed);
            reset.fetch_add(1,std::memory_order_release);
            sending=false;
        }
        return;
    }
    sending=true;
    // A render buffer can span several physics updates. Accumulate
    // the peaks until that buffer starts, keeping each stereo pair
    // together when the sound callback interrupts this publication.
    for(int i=0;i<Mix::Events;i++){
        auto& x=m.hits[i];
        if(!x[0]&&!x[1])continue;
        auto& edge=edges[i];
        auto before=edge.load(std::memory_order_relaxed);
        for(;;){
            auto y=std::bit_cast<std::array<float,2>>(before);
            y[0]=max(y[0],x[0]);y[1]=max(y[1],x[1]);
            if(edge.compare_exchange_weak(before,std::bit_cast<uint64_t>(y),std::memory_order_release,std::memory_order_relaxed))break;
        }
    }
}
double Synth::TreadVoice::sample(double rows,double pin,double lug,double rate,double hz){
    // Each wheel has its own pitch, amplitude variation and ringing
    // state. The hard pins excite a short metal resonance. Blocks
    // excite a low harmonic and filtered turbulence at the row rate.
    const double step=clamp(rows*rate/hz,0.,.49);
    const double scale=48000./hz;
    double amount=smooth(.46,.29,step);
    clock+=step;
    bool struck=clock>=strikeAt;
    random^=random<<13;random^=random>>17;random^=random<<5;
    double noise=double(random)/2147483648.-1.;
    // Retain the block count, but vary the point of contact within
    // each row. Four sets of studs should never lock into a buzzer.
    if(struck){
        strength=.72+.48*noise;
        strikeAt=1.5+.39*noise;
        pitch=1.+.27*strength-.19;
    }
    if(clock>=1.){clock-=1.;strikeAt-=1.;}
    double bell=0.;
    if(pin>.00002||abs(ring)+abs(velocity)>.00001){
        // A damped resonator with frequency independent of sample rate.
        // Set the energy from one contact on each new tread row.
        double k=2.*sin(pi*min(.24,2710.*pitch*sqrt(rate)/hz));
        double damping=min(.39,4120./hz);
        if(struck)velocity+=strength*pin*amount*1.04;
        velocity-=k*ring+damping*velocity;
        ring+=k*velocity;
        bell=.075*ring;
    }
    muffle+=min(.96,scale*.168)*(noise-muffle);
    double c=cos(2.*pi*clock),c2=2.*c*c-1.;
    double partial=c2*smooth(.46,.27,step*2.);
    double third=c*(2.*c2-1.)*smooth(.46,.27,step*3.);
    double pulse=c+.43*partial+.21*third;
    double air=muffle/sqrt(scale);
    // Overlap between rows limits the coherent part of a deep tread.
    // Keep the rough air and pin impacts responsive to groove depth.
    double hum=lug*(.0095*pulse*strength/(1.+3.*lug)+.050*air*(.71+.23*c));
    double tick=pin*(.0016*pulse+.024*(noise-muffle)*(.54+.23*c));
    return bell+amount*(hum+tick);
}
void Synth::render(float* l,float* r,int count,double sampleRate){
    using M=Mix;Mix end;
    for(int i=0;i<M::Count;i++)end[i]=inbox[i].load(std::memory_order_relaxed);
    if(!(sampleRate>=16000))sampleRate=48000;
    auto& p=state.v;
    const double scale=48000./sampleRate,dt=2*pi/sampleRate;
    auto packed=levels.load(std::memory_order_relaxed);
    auto controls=Mixer::unpack(packed);
    auto target=gain;
    for(int j=0;j<Mixer::Sources;++j)target[j]=controls.level[j]*.01;
    constexpr int night=Mixer::Sources,width=night+1;
    target[night]=controls.night;target[width]=controls.width*.5;
    if(!initialized){gain=target;initialized=true;}
    bool ramp=gain!=target;
    collect(scale,end[M::Rate],end[M::Master]>0.f);
    auto phaseStep=[&](int i,double hz){
        phase[i]+=dt*min(hz,.425*sampleRate);
        if(phase[i]>2*pi)phase[i]-=2*pi;
        return phase[i];
    };
    auto uniform=[&](){
        random^=random<<13;random^=random>>17;random^=random<<5;
        return double(random)/2147483648.-1.;
    };
    // The filtered turbulence has a fixed bandwidth in Hz. Above
    // 48 kHz it takes more noise samples to deliver the same energy.
    double density=std::sqrt(1./scale);
    double absorb=1.-std::exp(-dt*8990.);
    bool patterns=false;
    for(int k=0;k<4;++k){
        auto& tread=rollingTires[k];
        if(!tread.random){tread.random=0x63ac1931u+unsigned(k)*0x5b892221u;tread.clock=.171*k;}
        if(end[M::PinsFL+k]+end[M::LugsFL+k]+p[M::PinsFL+k]+p[M::LugsFL+k]>.00002||
           abs(tread.ring)+abs(tread.velocity)>.00001)patterns=true;
    }
    // Give the pressure envelope time to bridge consecutive soil cells.
    // Pitch and the main wheel loads still follow the faster control ramp.
    constexpr double attack=.0034;
    for(int i=0;i<count;i++){
        if(ramp){
            double step=min(1.,.004*scale);
            for(size_t j=0;j<gain.size();j++){
                gain[j]+=(target[j]-gain[j])*step;
                if(abs(target[j]-gain[j])<1.e-6)gain[j]=target[j];
            }
        }
        for(int j=0;j<M::Count;j++){
            double slew=j==M::Master?.0018:attack;
            if(j>=M::PackSnowL&&j<=M::PackStoneR)slew=.00077;
            p[j]+=(end[j]-p[j])*(slew*scale);
        }
        double v=p[M::Velocity],rate=clamp(double(p[M::Rate]),.17,2.);
        double cabin=p[M::Cabin];
        double motor=0.;
        for(int axle=0;axle<2;axle++)
            motor+=motors[axle].sample(axle,p[M::FrontHz+axle],p[M::FrontLoad+axle],rate,1./sampleRate,uniform());
        double alert=phaseStep(0,(246.+7.8*v)*rate);
        double reverse=(sin(alert)+.24*sin(alert*2.))*(.004+.008*smooth(.0,1.8,v))*p[M::Reverse];
        double pump=phaseStep(1,(39.+10.*p[M::ABS])*rate);
        double lift=0.;
        if(p[M::Spindle]>.0001){
            double motorPhase=phaseStep(2,(87.+82.*p[M::Spindle])*rate);
            lift=.023*p[M::Spindle]*(sin(motorPhase)+.55*sin(3.*motorPhase)+.63*sin(7.*motorPhase));
        }
        double events[2]{};
        if(playing)accents(events);
        double raw=uniform(),grit=raw*density;
        RoadVoice::Output patch[2];
        for(int j:{0,1})patch[j]=road[j].sample(state,j,rate,1./sampleRate,raw);
        double track[2]{};
        if(patterns)for(int k=0;k<4;++k){
            double signal=rollingTires[k].sample(p[M::RowsFL+k],p[M::PinsFL+k],p[M::LugsFL+k],rate,sampleRate);
            track[k%2]+=signal*(front(k)?.79:.68);
        }
        double fans[2]{},wash[2]{};
        for(int k=0;k<builder::count;++k)if(p[M::FanLevel+k]>1.e-5){
            // Blade passing frequency, its harmonics and broad air wash.
            // One clock per bank follows the same speed as the nine blades.
            double phase=phaseStep(7+k,p[M::FanHz+k]*rate);
            double beat=phase+.07*sin(phase+2.17*k);
            double note=.019*sin(beat)+.017*sin(2*beat)+.008*sin(3*beat)+.004*sin(7*beat);
            for(int j=0;j<2;j++){
                double level=p[M::FanLevel+k]*(.72+(j?-.61:.61)*p[M::FanPan+k]);
                fans[j]+=level*note;
                wash[j]+=level*(.155+.035*sin(beat));
            }
        }
        double rolls[2]{},rub[2]{};
        for(int k=0;k<4;k++)if(p[M::RollerFL+k]>1.e-5){
            // The broad reference stripe returns every 3 m. Ten ribs
            // pass per metre. Filter harmonics above the device limit.
            double hz=min(600.,p[M::RateFL+k]*rate);
            double beat=phaseStep(3+k,hz/3.);
            double seam=sq(sq(sq(.5+.5*cos(beat))));
            double texture=sin(beat*30.)*smooth(.42,.27,10.*hz/sampleRate);
            double spindle=sin(beat*12.+.17*sin(beat*2.+k));
            double gain=p[M::RollerFL+k];
            double tone=(.012*texture+.007*spindle)*(.82+.18*cos(beat*2.));
            double surface=.047+.084*seam;
            for(int j=0;j<2;j++){
                double level=gain*(.64+(j?-.58:.58)*p[M::PanFL+k]);
                rolls[j]+=level*tone;rub[j]+=level*surface;
            }
        }
        double stereo[2]{};
        for(int j=0;j<2;j++){
            auto& u=filters[j];
            auto filter=[&](double& t,double input,double k){t+=(input-t)*min(.98,k*scale);return t;};
            // Both sides hear the same rolling body, with independent
            // excitation at each wheel. Channel amplitudes still follow
            // the four patch loads, speeds and actual contact surfaces.
            double individual=uniform();
            double noise=(.905*individual+.425*raw)*density;
            double sub=filter(u.sub,.45*noise+.55*grit,.009);
            double low=filter(u.low,noise,.026);
            double mid=filter(u.mids,noise,.087);
            double high=filter(u.treble,noise,.392);
            double wind=filter(u.wind,.6*noise+.4*grit,.045);
            double vent=p[M::VentL+j];
            double contact=(.67*p[M::ThumpL+j]+.33*p[M::ThumpR-j]);
            auto sideAmount=[&](int lane){return .82*p[lane+j]+.18*p[lane+1-j];};
            double surface=.82*patch[j].road+.18*patch[1-j].road;
            double scuff=.81*patch[j].tire+.19*patch[1-j].tire;
            double air=sq(p[M::Wind])*(.45*wind+.047*mid+.012*high)*(1.+.16*patch[j].wind);
            auto ring=[&](double& x,double& dx,double freq,double decay,double drive){
                double k=min(.72,dt*freq*rate);
                x+=k*dx;dx+=k*(drive-x-decay*dx);
                return x;
            };
            double drops=0.,blades=0.;
            if(p[M::Rain]>.0001){
                double amt=p[M::Rain];
                // Sparse impacts excite the outer panel and the canopy.
                // Keep the arrival rate per second independent of hardware.
                double impulse=abs(individual)>1.-scale*rate*(.0011+.00295*amt)?individual/scale:0.;
                double roof=ring(u.drip,u.skin,761.+112.*j+203.*mid,.098,impulse);
                double pane=ring(u.glass,u.pane,2377.+148.*j+260.*low,.127,impulse);
                double shower=filter(u.rain,noise,.107);
                drops=amt*((.046+.016*vent)*(high-shower)+.11*shower+.046*wind);
                drops*=1.-.52*cabin*(1.-vent);
                drops+=(.317*roof+.168*pane)*(.48+.52*amt)*(.62+.52*cabin);
            }
            if(p[M::StrokeL+j]+p[M::BladeSeat]>.0001){
                double blade=ring(u.blade,u.brush,224.+18.*j+79.*p[M::StrokeL+j],.47,low);
                blades=(p[M::StrokeL+j]*(.066*(mid-low)+.091*low+.043*blade)+
                        p[M::BladeSeat]*(.147*low+.052*blade+.018*mid))*(.33+.67*cabin);
            }
            double shunt=max(.5*contact,double(p[M::Impact]));
            double rise=max(0.,shunt-u.old);
            u.old=shunt;u.env=min(1.,u.env*(1-.00019*scale)+rise*1.7);
            double boom=filter(u.vibr,grit,.018);
            double thump=(.64*low+1.5*sub+.74*boom)*u.env;
            double strike=p[M::Impact]*(.43*mid+.16*high+.045*noise+.18*boom);
            double scrape=(.31*p[M::Metal]+.13*p[M::Grinding])*(high+.45*noise);
            double breaking=0.;
            if(p[M::Ringing]>.0001||p[M::Clips]>.0001||p[M::Brittle]>.0001||p[M::Inflator]>.0001){
                double pitch=.32+.68*std::sqrt(min(1.7,double(p[M::Rate])));
                auto resonate=[&](int n,double hz,double drag,double drive){
                    auto& x=u.position[n];auto& dx=u.velocity[n];
                    double s=min(.814,dt*hz*pitch);
                    x+=s*dx;
                    dx+=s*(drive-x-drag*dx);
                    return x;
                };
                double side=1.+(j?-.33:.33)*p[M::Pan];
                double tick=filter(u.click,abs(individual)>.993?individual*density:0.,.267);
                double fragment=filter(u.chip,abs(raw)>.982?grit:0.,.47);
                double buckle=filter(u.fold,abs(raw)>.973?grit:0.,.153);
                // The large panel modes carry the first pulse. Short,
                // offset high-Q modes carry crazing, crackle and rattle.
                double shell=resonate(0,84.,.33,grit)*.68+resonate(1,153.+j*4.,.23,grit)*.33;
                double crush=resonate(2,315.+j*17.,.35,noise)*.143+resonate(3,651.,.183,buckle)*.386;
                double glass=resonate(4,2407.+j*97.,.11,fragment)*.375+resonate(5,5974.,.129,tick)*.295;
                double trim=resonate(6,1231.+j*41.,.128,tick)*.37;
                double breakup=(glass+.094*(noise-mid))*p[M::Brittle]+(trim+.126*mid)*p[M::Clips];
                double inflator=p[M::Inflator]*(.224*mid+.576*sub+.064*high);
                breaking=pitch*(side*(breakup+p[M::Crush]*crush+.36*shell*p[M::Ringing])+inflator);
            }else if(u.position[0]!=0.){
                u.position.fill(0.);u.velocity.fill(0.);u.chip=u.click=u.fold=0.;
            }
            double absPulse=p[M::ABS]*(.052*mid+.019*sin(2.*pump)+.007*sin(6.*pump));
            double drag=p[M::SlideL+j]*(.24*(high-low)+.14*mid+.14*grit*low);
            double gust=vent*sq(p[M::Wind])*(.61*wind+1.24*sub)*(.83+.29*patch[j].wind);
            double venting=sideAmount(M::AirL)*(.131*(high-mid)+.047*(noise-high)+.06*mid);
            double patternsHere=.84*track[j]+.16*track[1-j];
            double rollers=rolls[j]+rub[j]*(.68*mid-.45*low+.27*high);
            air+=fans[j]+wash[j]*(.66*wind+.11*mid+.22*sub);
            double external=gain[Mixer::SurfaceNoise]*(surface+rollers)+gain[Mixer::Air]*air+
                            gain[Mixer::Tire]*(scuff+venting+patternsHere)+gain[Mixer::Motor]*reverse+
                            gain[Mixer::Body]*(scrape+lift+drag);
            double insulated=filter(u.cabin,external,.113);
            double o=mix(external,insulated*.71,cabin*(1.-.78*vent))+
                     gain[Mixer::Air]*gust*(.48+.52*cabin)+gain[Mixer::SurfaceNoise]*drops+
                     gain[Mixer::Motor]*motor*(1.-.29*cabin)+gain[Mixer::Body]*(thump+strike+breaking+blades)+
                     gain[Mixer::Tire]*absPulse+events[j];
            // Air and trim absorb the extreme top of the spectrum.
            // Retain transient detail without full-band noise from every
            // contact. These poles track Hz across output devices.
            u.high1+=(o-u.high1)*absorb;
            u.high2+=(u.high1-u.high2)*absorb;
            o=u.high2;
            u.hp=filter(u.tone,o,.0018);
            stereo[j]=(o-u.hp)*p[M::Master]*1.65;
        }
        double center=.5*(stereo[0]+stereo[1]),sides=.5*gain[width]*(stereo[0]-stereo[1]);
        // The same envelope controls both channels. A one-sided impact
        // mustn't pull the rest of the car toward the opposite speaker.
        crest=max(abs(center)+abs(sides),crest*(1.-.000255*scale));
        double trim=1.;
        if(gain[night]>0.&&crest>.085)
            trim=mix(1.,1./sqrt(1.+8.5*(crest-.085)),gain[night]);
        auto limit=[&](double s){
            s*=trim;
            return float(s/sqrt(1.+s*s));
        };
        l[i]=limit(center+sides);r[i]=limit(center-sides);
    }
    if(packed&monitorBit){
        std::array<float,2> peak{};
        for(int i=0;i<count;i++){
            peak[0]=max(peak[0],std::abs(l[i]));
            peak[1]=max(peak[1],std::abs(r[i]));
        }
        // One writer. A concurrent read clears the old interval and
        // places these peaks in the new one. Never wait on the UI.
        auto before=meter.load(std::memory_order_relaxed);
        auto pair=std::bit_cast<std::array<float,2>>(before);
        for(int j:{0,1})pair[j]=max(pair[j],peak[j]);
        if(!meter.compare_exchange_strong(before,std::bit_cast<uint64_t>(pair),std::memory_order_release))
            meter.store(std::bit_cast<uint64_t>(peak),std::memory_order_release);
    }
}
}

