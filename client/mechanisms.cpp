#include "sound.hpp"
#include <bit>

namespace pg::audio {
namespace {
// The listening position follows the car. A separated panel can land
// behind the driver, slow down on the pavement and recede into the distance.
std::array<double,2> stereo(V local){
    V delta=local-V{1.4,0.,.74};
    double pan=clamp(delta.y/(1.13+.16*abs(delta.x)),-1.,1.);
    double distance=1./sqrt(1.+.115*sq(max(0.,norm(delta)-1.4)));
    return {distance*sqrt(.55+.45*pan),distance*sqrt(.55-.45*pan)};
}
}
void Pickup::looseSounds(const State& a,Pose frame,bool continuous,const builder::Track* track){
    if(!continuous){queued=0;props={};contact={};supports={};}
    auto& bank=a.bridges;
    auto strike=[&](Mix::Event type,V at,double amplitude){
        V local=frame.local(at);
        double metres=norm(local-V{1.4,0.,.74});
        if(metres>88.||amplitude<.01||queued==int(echoes.size()))return;
        auto gain=stereo(local);
        for(auto& side:gain)side*=amplitude;
        echoes[queued++]={a.clock+metres/343.,gain,type};
    };
    if(!continuous||bank.touched)stops.sample(bank,continuous,[&](int id,double loss){
        // The lower end makes contact with the stop. Propagate this
        // sound through air, even if the tires have left the deck.
        const auto& d=tilt::decks[id];
        bool narrow=d.half.x<1.;
        double approach=bank.angle(id)>0.?-1.:1.;
        auto end=bank.pose(id)*V{0.,d.half.y*approach,d.half.z};
        strike(narrow?Mix::KeyStop:Mix::SlabStop,end,
               .14+.86*std::cbrt(sat((loss-.25)/(narrow?155.:950.))));
    });
    if(bank.touched&&tilt::bounds(a.body.p,5.))for(int i=0;i<4;i++){
        auto& m=contact[i];auto& w=a.wheels[i];
        int id=telemetry::DeckPoint::plate(bank,w,200.);
        if(continuous&&id>=0&&m.plate!=id&&a.clock-m.struck>.115){
            double gain=sqrt(sat(w.load/3700.))*smooth(.36,5.,abs(w.surfaceSpeed));
            if(gain>.04){
                strike(Mix::Seam,w.contact,gain);
                m.struck=a.clock;
            }
        }
        m.plate=id;
    }
    auto& yard=site();
    auto& rubber=a.bundles;
    for(auto bits=rubber.touched;bits;bits&=bits-1){
        int k=std::countr_zero(bits);
        const auto& stack=rubber.stacks[k];
        auto& m=supports[k];
        bool awake=rubber.live&(1u<<k);
        if(continuous&&awake){
            auto& at=yard.objects[yard.bundles[k]].center;
            const double impulse=max(0.,stack.work-m.prior);
            // The very first overlap can wake a tier a fraction of a
            // millisecond before any appreciable impulse is delivered.
            if(!m.moving&&impulse>1.){
                strike(Mix::Belt,at,.18+.82*std::cbrt(sat(impulse/100.)));
                m.moving=true;
            }
            // A second sound only follows an actual loss at the stop.
            // Several belts may seat in quick succession on one post.
            double lost=stack.bottom-m.stop;
            if(lost>2.&&a.clock-m.seated>.128){
                strike(Mix::Backing,at,.15+.85*std::cbrt(sat(lost/460.)));
                m.seated=a.clock;
            }
        }
        if(!continuous||!awake)m.moving=awake;
        m.prior=stack.work;m.stop=stack.bottom;
    }
    auto& loose=a.markers;
    auto sound=[&](int k,int id,const LooseMarker& m){
        if(!loose.displaced(id))return;
        auto& previous=props[k];
        auto& body=loose.bodies[id];
        V v=body.velocity.value(),spin=body.spin.value();
        // Delta momentum catches both ricochets and the moment a
        // falling rim hits the slab. Ignore smooth rolling and gravity.
        V dv=v-previous.v;
        double edge=m.ball()?0.:norm(spin-previous.spin)*m.height()*.39;
        double speed=norm(dv)+edge;
        previous.v=v;previous.spin=spin;
        if(!continuous||speed<.27||a.clock-previous.at<.046)return;
        previous.at=a.clock;
        auto pose=body.pose(m);
        V local=frame.local(pose.p+pose.r.c*m.balance());
        double metres=norm(local-V{1.4,0.,.74});
        if(metres>88.)return;
        auto gain=stereo(local);
        // Keep a little diffuse sound from the hard apron beyond
        // the bumper. The initial ball strike is also felt in the car.
        double strength=sqrt(sat((speed-.23)/(m.ball()?9.1:5.7)));
        for(auto& side:gain)side=strength*std::pow(side,.695);
        // A cone weighs much less than a full drum and lands on a flexible base.
        if(m.type==MarkerType::Cone)for(auto& channel:gain)channel*=.41;
        auto type=m.ball()?Mix::Ball:m.type==MarkerType::Barrel?Mix::Barrel:
            (edge>norm(dv)*.68||abs(pose.r.c.z)<.43)?Mix::PinTip:Mix::Pin;
        if(queued<int(echoes.size()))echoes[queued++]={a.clock+metres/343.,gain,type};
    };
    if(loose.count){
        for(int k=0;k<apron::total;k++){
            int id=int(yard.apronFirst)+k;
            sound(k,id,yard.markers[id]);
        }
        if(track&&track->objects){
            const auto& lane=builder::placed(*track);
            lane.each([&](int id){sound(apron::total+id-builder::LaneObjects::first,id,lane.at(id));});
        }
    }
    for(int k=0;k<queued;){
        auto& sound=echoes[k];
        if(sound.at>a.clock){++k;continue;}
        auto& pair=pending.hits[sound.type];
        for(int j=0;j<2;j++)pair[j]=max(double(pair[j]),sound.gain[j]);
        echoes[k]=echoes[--queued];
    }
}
void Pickup::sample(const State& a,Pose frame,const builder::Track* track){
    if(ready&&a.tick==tick&&a.clock==clock)return;
    const auto& f=a.shell.impactFrame;
    double dt=a.clock-clock;
    bool continuous=ready&&a.tick==tick+1&&dt>0.&&dt<.003;
    if(read||!continuous){pending={};pressureTicks=0;}
    // Work on a bed can start and finish between two displayed frames.
    // Integrate all 2 ms readings, including zeroes between impressions.
    if(a.soil.touched)pending.addCompaction(a);
    ++pressureTicks;
    read=false;
    if(!continuous||a.markers.count||queued||a.bridges.touched||a.bundles.touched)looseSounds(a,frame,continuous,track);
    if(!continuous){previous={};releasing={};fired.fill(-1.);}
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        auto& tire=casings[i];tire.read(w,continuous);
        if(tire.release>.01||tire.beat>.01){
            auto pan=stereo({front(i)?2.87:0.,side(i)*.79,.25});
            for(int j=0;j<2;j++){
                auto& burst=pending.hits[Mix::Rupture][j];
                auto& thud=pending.hits[Mix::Thud][j];
                burst=max(double(burst),tire.release*pan[j]);
                thud=max(double(thud),tire.beat*pan[j]);
            }
        }
        double u=w.brake.absScale;
        bool dump=continuous&&u<pressure[i]-.00001&&a.inputs.brake>.02&&
                  a.inputs.enabled(Controls::NoABS)&&w.load>100.&&!w.detached;
        if(dump&&!releasing[i]&&a.clock-fired[i]>.047){
            auto& channel=pending.hits[Mix::Valve];
            double strength=(.25+.75*sat(a.inputs.brake))*sat((pressure[i]-u)/.037);
            for(int j=0;j<2;j++)channel[j]=max(double(channel[j]),strength*(j==i%2?.94:.60));
            fired[i]=a.clock;
        }
        pressure[i]=u;releasing[i]=dump;
    }
    for(int i=1;i<panelCount;i++){
        Panel id=Panel(i);
        auto& last=previous[i];
        auto& p=f.parts[i];
        bool moving=p.moving>0.;
        if(!moving&&!last.moving&&last.failed==p.failed)continue;
        V at=moving?frame.local(p.pose.p):last.moving?last.at:
            V{(isDoor(id)?(i<3?1.95:.86):id==Panel::Tail||id==Panel::Deck||onTrunk(id)?-.4:3.26),.88*panelSide(id),.66};
        auto pan=stereo(at);
        auto hit=[&](Mix::Event event,double strength){
            if(!continuous)return;
            for(int j=0;j<2;j++){
                auto& slot=pending.hits[event][j];
                slot=max(double(slot),sat(strength)*pan[j]);
            }
        };
        bool open=p.withdrawn,broken=p.checkBreak>0.,loose=p.free>0.;
        double speed=continuous&&moving&&last.moving?(p.angle-last.angle)/dt:0.;
        double mass=sqrt(panelMass(id)/24.6);
        if(open&&!last.open&&p.handle>0.)hit(Mix::Release,.68+.23*mass);
        if(last.open&&!moving)hit(Mix::Seat,(.48+.38*mass)*(.8+.34*sat(abs(last.speed)/.86)));
        if(open&&!loose&&!broken&&p.pinned==3){
            double pocket=isDoor(id)?.948:p.limit-.023;
            if(pocket>0.&&p.angle>=pocket&&!p.closing&&!last.checked){
                hit(Mix::Detent,.31+.34*sat(speed/1.7));last.checked=true;
            }else if(p.angle<pocket-.14)last.checked=false;
            if(id==Panel::Deck&&p.handle>0.)
                pending[Mix::Spindle]=max(double(pending[Mix::Spindle]),sat(abs(speed)/.86));
        }
        int pins=std::popcount(p.failed&~last.failed);
        if(pins||(loose&&!last.loose)||(broken&&!last.broken))
            hit(Mix::Tear,(.49+.51*mass)*(.57+.17*pins+.3*loose));
        double force=continuous&&moving?max(0.,p.impulse-last.impulse)/dt:0.;
        if(continuous&&moving&&!p.settled){
            // Ignore the static weight and use the rise in normal force
            // for the knock. A scrape has its own friction-work signal.
            double knock=force-max(920.+panelMass(id)*gravity,last.force);
            if(knock>110.&&a.clock-last.knockAt>.020){
                hit(Mix::Contact,sqrt(sat(knock/(5000.+18000.*mass)))*(.47+.53*mass));
                last.knockAt=a.clock;
            }
            double slip=sqrt(sat((p.sliding-last.sliding)/(dt*(490.+370.*mass))));
            for(int j=0;j<2;j++)
                pending[Mix::SlideL+j]=max(double(pending[Mix::SlideL+j]),slip*pan[j]);
        }
        if(!moving)last={};
        last.moving=moving;last.loose=loose;last.failed=p.failed;
        last.broken=broken;last.open=open;last.at=at;
        last.angle=p.angle;last.speed=speed;last.force=force;
        last.impulse=p.impulse;last.sliding=p.sliding;
    }
    ready=true;tick=a.tick;clock=a.clock;
}
Mix Pickup::take(const Car& car,bool inside,double volume,double rate){
    auto m=measure(car,inside,volume,rate);
    if(pressureTicks&&tick==car.state.tick&&clock==car.state.clock)
        for(int i=Mix::PackSnowL;i<=Mix::PackStoneR;i++)m[i]=pending[i]/pressureTicks;
    m.hits=pending.hits;
    if(inside)for(int i=Mix::Barrel;i<Mix::Events;i++)
        for(int j=0;j<2;j++)m.hits[i][j]*=float(.53+.37*m[Mix::VentL+j]);
    for(int i=Mix::SlideL;i<=Mix::Spindle;i++)m[i]=pending[i];
    // Slow playback can draw one solved state several times. Hold its
    // continuous levels but never retrigger a latch on a repeated draw.
    pending.hits={};read=true;
    return m;
}

// Construct a small set of damped modes once, outside the sound callback.
// The second pawl, weather seal and broken tabs excite different modes at
// different times. Frequencies and loss factors are estimates.
const Synth::Bank& Synth::sounds(){
    static const Bank bank=[]{
        Bank data{};
        uint32_t bits=0xbb95a157;
        auto uniform=[&](){
            bits^=bits<<13;bits^=bits>>17;bits^=bits<<5;
            return double(bits)/2147483648.-1.;
        };
        auto mode=[&](Mix::Event type,double ms,double amplitude,double hz,double decayMS,double attackMS=.23){
            int start=int(ms*48.);
            double phase=0.,level=amplitude,rise=1.;
            double damp=std::exp(-1./(48.*decayMS)),build=std::exp(-1./(48.*attackMS));
            double step=2*pi*hz/48000.;
            for(int i=start;i<length&&abs(level)>.000003;i++){
                data[type][i]+=float(sin(phase)*level*(1.-rise));
                phase+=step;level*=damp;rise*=build;
            }
        };
        auto burst=[&](Mix::Event type,double ms,double amount,double decayMS,double cutoff){
            double fast=0.,slow=0.,loss=std::exp(-1./(48.*decayMS));
            for(int i=int(48.*ms);i<length&&amount>.000003;i++){
                fast+=cutoff*(uniform()-fast);
                slow+=cutoff*.22*(fast-slow);
                data[type][i]+=float((fast-slow)*amount);
                amount*=loss;
            }
        };
        auto pawl=[&](Mix::Event type,double start,double k,double f){
            burst(type,start,.37*k,4.,.58);
            mode(type,start,.29*k,2070.*f,4.2);
            mode(type,start+.31,.19*k,3671.*f,3.8);
            mode(type,start+.43,.33*k,731.*f,9.);
            mode(type,start+1.6,.24*k,295.*f,14.);
        };
        pawl(Mix::Release,0.,.82,1.08);pawl(Mix::Release,16.,.48,.93);
        mode(Mix::Release,4.,.26,122.,22.,1.4);
        burst(Mix::Release,2.,.38,29.,.047);
        burst(Mix::Seat,0.,.42,19.,.18);
        mode(Mix::Seat,0.,.68,71.,43.,2.1);
        mode(Mix::Seat,1.,.51,108.,34.,.9);
        mode(Mix::Seat,1.6,.22,181.,22.);
        mode(Mix::Seat,2.,.28,247.,17.);
        pawl(Mix::Seat,3.,.69,.84);pawl(Mix::Seat,12.7,.45,.75);
        burst(Mix::Seat,15.,.26,45.,.028);
        mode(Mix::Detent,0.,.39,128.,22.);
        mode(Mix::Detent,0.,.37,351.,11.);
        burst(Mix::Detent,0.,.55,9.,.19);
        mode(Mix::Detent,7.,.21,527.,8.);
        for(int j=0;j<5;j++){
            double ms=j?j*5.+uniform()*1.7:0.;
            double k=1./(1.+j*.57);
            burst(Mix::Tear,ms,.66*k,6.,.65);
            mode(Mix::Tear,ms,.37*k,655.+432.*j,18.);
            mode(Mix::Tear,ms,.27*k,3316.-137.*j,8.);
        }
        mode(Mix::Tear,1.,.22,151.,40.);
        mode(Mix::Contact,0.,.35,98.,49.);
        mode(Mix::Contact,.47,.44,191.,37.);
        mode(Mix::Contact,1.3,.28,337.,33.);
        mode(Mix::Contact,.27,.25,836.,19.);
        mode(Mix::Contact,3.,.18,1635.,18.);
        burst(Mix::Contact,0.,.54,16.,.51);
        mode(Mix::Valve,0.,.43,324.,5.6);
        mode(Mix::Valve,0.,.52,834.,3.3);
        mode(Mix::Valve,.4,.19,1731.,2.1);
        burst(Mix::Valve,0.,.57,3.,.43);
        // Broad hollow drum, narrow plastic pin, cap chatter and a
        // shorter elastic ball impact. Render once, outside the callback.
        burst(Mix::Barrel,0.,.60,6.1,.23);
        mode(Mix::Barrel,0.,.61,125.,38.);
        mode(Mix::Barrel,.4,.53,217.,21.);
        mode(Mix::Barrel,1.3,.25,547.,12.5);
        mode(Mix::Barrel,3.8,.29,867.,16.);
        burst(Mix::Pin,0.,.44,7.2,.43);
        mode(Mix::Pin,0.,.46,268.,21.);
        mode(Mix::Pin,.51,.51,473.,26.);
        mode(Mix::Pin,.8,.36,921.,11.);
        mode(Mix::Pin,2.,.18,1698.,14.);
        burst(Mix::PinTip,0.,.75,4.2,.51);
        mode(Mix::PinTip,0.,.44,313.,16.);
        mode(Mix::PinTip,.33,.32,704.,9.);
        mode(Mix::PinTip,.49,.30,1412.,13.);
        mode(Mix::PinTip,.82,.22,2185.,8.);
        burst(Mix::Ball,0.,.61,5.,.31);
        mode(Mix::Ball,0.,.63,87.,31.,.71);
        mode(Mix::Ball,.31,.51,173.,25.);
        mode(Mix::Ball,.54,.27,257.,21.);
        mode(Mix::Ball,1.,.34,552.,12.);
        // A tire onto a steel edge has a short upper partial. A stopped
        // beam has an initial crack followed by a much lower flexural mode.
        burst(Mix::Seam,0.,.47,2.1,.55);
        mode(Mix::Seam,0.,.53,568.,8.);
        mode(Mix::Seam,.14,.35,1374.,4.7);
        mode(Mix::Seam,.36,.63,182.,17.);
        burst(Mix::KeyStop,0.,.74,4.,.58);
        mode(Mix::KeyStop,0.,.55,1715.,12.);
        mode(Mix::KeyStop,.21,.56,795.,19.);
        mode(Mix::KeyStop,.28,.66,371.,41.);
        mode(Mix::KeyStop,.48,.41,193.,29.);
        mode(Mix::KeyStop,3.8,.24,1144.,48.);
        burst(Mix::SlabStop,0.,.72,5.,.53);
        mode(Mix::SlabStop,0.,.48,1243.,9.);
        mode(Mix::SlabStop,.33,.31,676.,24.);
        mode(Mix::SlabStop,.53,.58,211.,39.);
        mode(Mix::SlabStop,.93,.71,93.,69.,.83);
        mode(Mix::SlabStop,3.9,.26,387.,45.);
        // Low rubber thud and the shorter, higher knock at the rigid
        // backing are separate events with independent arrival times.
        burst(Mix::Belt,0.,.56,6.1,.18);
        mode(Mix::Belt,0.,.73,78.,33.,.57);
        mode(Mix::Belt,.47,.32,166.,19.);
        mode(Mix::Belt,2.,.28,306.,12.);
        burst(Mix::Backing,0.,.69,3.8,.56);
        mode(Mix::Backing,0.,.58,328.,26.);
        mode(Mix::Backing,.22,.71,151.,39.);
        mode(Mix::Backing,.42,.28,1176.,13.);
        mode(Mix::Backing,1.31,.24,687.,32.);
        // A brief opening crack and the subsequent pressure hiss have
        // different lifetimes. A folded sidewall also carries a lower
        // knock at each pass through the footprint.
        burst(Mix::Rupture,0.,.86,7.,.69);
        mode(Mix::Rupture,0.,.50,2541.,3.4);
        mode(Mix::Rupture,.21,.56,734.,13.);
        mode(Mix::Rupture,.6,.78,178.,24.,.62);
        mode(Mix::Rupture,1.3,.59,92.,42.,.76);
        burst(Mix::Thud,0.,.46,3.8,.26);
        mode(Mix::Thud,0.,.32,633.,6.);
        mode(Mix::Thud,.16,.66,207.,12.);
        mode(Mix::Thud,.89,.73,89.,23.,.81);
        constexpr double peaks[Mix::Events]={.19,.47,.23,.38,.38,.067,.37,.31,.32,.40,.122,.43,.62,.48,.54,.42,.239};
        for(int j=0;j<Mix::Events;j++){
            auto& row=data[j];
            double peak=0.;
            for(float x:row)peak=max(peak,abs(double(x)));
            for(int k=0;k<length;k++)row[k]*=float(peaks[j]/peak*sat((length-1-k)/256.));
        }
        return data;
    }();
    return bank;
}
void Synth::collect(double scale,double speed,bool audible){
    auto epoch=reset.load(std::memory_order_acquire);
    if(epoch!=generation||!audible){playing=0;generation=epoch;}
    for(int j=0;j<Mix::Events;j++){
        auto [l,r]=std::bit_cast<std::array<float,2>>(edges[j].exchange(0,std::memory_order_acquire));
        if(!audible||(!l&&!r))continue;
        int slot=playing;
        if(playing<int(voices.size()))++playing;
        else{
            slot=0;
            for(int i=1;i<playing;i++)if(voices[i].cursor>voices[slot].cursor)slot=i;
        }
        voices[slot]={samples[j].data(),0.,scale*(.29+.71*std::sqrt(clamp(speed,.015625,2.))),{l,r},(j==Mix::Valve||j==Mix::Rupture||j==Mix::Thud)?Mixer::Tire:j>=Mix::Seam&&j<=Mix::SlabStop?Mixer::SurfaceNoise:Mixer::Body};
    }
}
void Synth::accents(double (&pair)[2]){
    for(int n=0;n<playing;){
        auto& v=voices[n];
        int i=int(v.cursor);
        double value=mix(v.sound[i],v.sound[i+1],v.cursor-i)*gain[v.source];
        pair[0]+=value*v.gain[0];pair[1]+=value*v.gain[1];
        v.cursor+=v.step;
        if(v.cursor>=length-1)v=voices[--playing];else ++n;
    }
}
} // namespace pg::audio
