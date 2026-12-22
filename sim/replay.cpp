#include "replay.hpp"
#include "setupfile.hpp"
#include "crash.hpp"
#include "arch.hpp"
#include "telemetry.hpp"
#include <fstream>
#include <iomanip>
#include <cstring>
#include <cstddef>
#include <stdexcept>
#ifdef __APPLE__
#include <compression.h>
#endif
namespace pg {
namespace {
struct FileHeader {
    uint32_t magic=0,revision=spec::version,bytes=0,count=0;
    uint64_t hash=0;
};
constexpr uint32_t recordingID=0x50475243,ghostID=0x50474748;
// Preserve trajectories recorded with ungoverned motor speeds or
// gross lift-off compensation before the signed pedal blend.
// Old inputs can coexist with new ones after a drive is resumed. This
// metadata is for the recorder only. Never pass it to the car.
constexpr uint32_t recordingVersion=0x20261231,bookVersion=0x20261232,legacyShaft=0x80000000u;
constexpr uint32_t laneVersion=0x20261233,laneBook=0x20261234;
constexpr uint32_t looseVersion=0x20261235,looseBook=0x20261236;
// Each generation keeps the six existing layout tags. Older inputs
// retain the cutoff they used, including within a resumed drive.
constexpr uint32_t signedBrake=0x10,legacyLift=0x40000000u;
constexpr uint32_t bodyPulse=0x20,liveSetup=0x30,legacyImpact=0x20000000u;
bool soft(const FileHeader& h){return h.revision==looseVersion||h.revision==looseBook;}
bool extended(const FileHeader& h){return h.revision==laneVersion||h.revision==laneBook||soft(h);}
bool cardFile(const FileHeader& h){return h.revision==bookVersion||h.revision==laneBook||h.revision==looseBook;}
void integrate(Car& c,Controls u){
    auto mode=(u.flags&legacyShaft)?ShaftControl::LegacyReplay:
        (u.flags&legacyLift)?ShaftControl::GrossLiftReplay:ShaftControl::Governed;
    auto impacts=(u.flags&legacyImpact)?ImpactPolicy::LegacyReplay:ImpactPolicy::Current;
    u.flags&=~(legacyShaft|legacyLift|legacyImpact);
    c.step(u,spec::tick,mode,nullptr,impacts);
}
template<class T> void put(std::ofstream& file,const T& data) {
    static_assert(std::is_trivially_copyable_v<T>);
    file.write(reinterpret_cast<const char*>(&data),sizeof(T));
}
template<class T> bool get(std::ifstream& file,T& data){
    static_assert(std::is_trivially_copyable_v<T>);
    return bool(file.read(reinterpret_cast<char*>(&data),sizeof(T)));
}
struct Playback {
    uint32_t flags=0,edits=0;
};
bool readHeader(std::ifstream& file,FileHeader& h,library::Slot& entry,Playback& playback){
    if(!get(file,h)||h.magic!=recordingID||h.count>Recording::limit())return false;
    uint32_t generation=0;
    for(auto offset:{signedBrake,bodyPulse,liveSetup})
        if(h.revision>=recordingVersion+offset&&h.revision<=looseBook+offset)generation=offset;
    h.revision-=generation;
    if(h.revision!=spec::version&&h.revision!=recordingVersion&&h.revision!=bookVersion&&!extended(h))return false;
    if(generation==liveSetup&&(!get(file,playback.edits)||!playback.edits||playback.edits>Recording::limit()))return false;
    if(generation<bodyPulse)playback.flags|=legacyImpact;
    if(!generation)playback.flags|=h.revision==spec::version?legacyShaft:legacyLift;
    if(h.bytes==sizeof(State)||h.bytes==shuttleState||h.bytes==postState||h.bytes==drivenState||h.bytes==stackState){
        // A drive can start mid-stroke or during a collision with props.
        // Confirm that full-size state is actually used when loading.
    }else if(extended(h)){
        if(h.bytes!=(soft(h)?soilState:fixedState))return false;
    }else if(h.bytes!=fixedState&&h.bytes!=offsetof(State,bridges)&&h.bytes!=offsetof(State,markers))return false;
    bool indexed=cardFile(h);
    if(indexed&&(!get(file,entry.info)||!entry.info.valid()))return false;
    entry.steps=int(h.count);
    entry.status=indexed?library::Slot::Recorded:library::Slot::Earlier;
    return true;
}
bool publish(std::ofstream& stream,fs::path temporary,const fs::path& final){
    stream.flush();stream.close();
    if(!stream)return false;
    std::error_code e;fs::rename(temporary,final,e);
    return !e;
}
bool reasonable(const Car& c){
    if(c.spec.revision!=spec::version||c.spec.load.study!=Study::None||!c.healthy())return false;
    const auto& s=c.spec;
    if(!s.road.track.valid()||(s.road.track.enabled&&!archOpen(s.road))||!c.state.soil.valid(s.road))return false;
    // A drive can be restored while stopped or opened as the source for
    // a new experiment. Reject an unusable setup before the first step,
    // including settings that are dormant in this recording.
    if(!(s.coldKPa>0.&&s.coldKPa<2500.&&s.initialSOC>=0.&&s.initialSOC<=1.&&
         abs(s.packC)<200.&&abs(s.road.air)<150.&&abs(s.road.pavement)<200.&&
         abs(s.road.grade)<5.&&abs(s.road.curbHeight)<5.&&abs(s.road.curbAngle)<10.&&
         abs(s.road.curbX)<1.e6&&s.stiffness>0.&&s.stiffness<10.&&s.yield>0.&&s.yield<10.))return false;
    for(double gain:{s.grip,s.damping,s.drag,s.power,s.steeringAssist})
        if(!(gain>=0.&&gain<10.))return false;
    auto& shell=c.state.shell;
    if(!validFrame(shell.impactFrame,true)||!c.state.trolley.healthy()||
       shell.lastNode< -1||shell.lastNode>=int(structureDef().size())||
       (shell.lastObject<Trolley::id&&!MarkerLoads::fixture(shell.lastObject))||shell.lastObject>=int(site().objects.size()))return false;
    if(!(norm2(c.spec.carrier)<1.e4&&norm2(c.spec.road.wind)<1.e6&&norm2(c.spec.load.cargo)<1.e4))return false;
    for(auto& w:c.state.wheels){
        if(w.material>=Surface::Count||w.detached>1||!std::isfinite(w.phase))return false;
        if(!(norm2(w.damage.mount)<1.&&abs(w.angle)<10.&&abs(w.damage.tie)<1.&&norm2(w.freePos)<1.e14))return false;
        for(auto& b:w.tire.band)
            if(b.surface>=Surface::Count||!(b.film>=0.&&b.film<=7.001&&b.depth>=0.&&b.depth<=.02))return false;
    }
    if(adjustable(s.road)&&!(s.road.curbHeight>=0.&&s.road.curbHeight<=curbMax))return false;
    return c.spec.road.constant<Surface::Count && c.spec.road.layout<=Fixture::AdjustableCurb&&c.state.markers.valid(s.road)&&c.state.posts.valid(s.road,true) && c.state.bridges.valid(s.road) && c.state.bundles.valid(s.road) && c.state.driven.valid(s.road)&&c.state.shuttles.valid(s.road,c.state.clock)&&c.state.drums.valid(s.road,c.state.clock) &&
        c.spec.load.driver>=0 && c.spec.load.driver<500 && c.spec.load.passenger>=0 &&
        c.spec.load.passenger<500 && c.spec.load.ballast>=0 && c.spec.load.ballast<2000;
}
}
bool Recording::acceptable(const Car& car){return reasonable(car);}
library::Slot library::describe(const fs::path& path,bool verify){
    Slot entry;
    std::error_code e;
    if(path.empty()||!fs::exists(path,e))return entry;
    std::ifstream file;
    if(fs::is_regular_file(path,e)&&!fs::is_symlink(path,e))file.open(path,std::ios::binary);
    FileHeader h{};
    Playback playback;
    if(readHeader(file,h,entry,playback)){
        auto n=uintmax_t(file.tellg())+wire::Configuration::size(extended(h))+h.bytes+sizeof(uint64_t)+sizeof(Controls)*h.count;
        n+=playback.edits*sizeof(SetupEdit);
        if(fs::file_size(path,e)==n&&!e){
            if(!verify)return entry;
            // Keep a known-good previous version if a damaged primary
            // would otherwise replace it. The payload is hashed in order.
            std::array<char,32768> buf;
            uint64_t hash=digest(nullptr,0);
            while(file.read(buf.data(),buf.size())||file.gcount())
                hash=digest(buf.data(),size_t(file.gcount()),hash);
            if(cardFile(h))hash=digest(&entry.info,sizeof(entry.info),hash);
            if(file.eof()&&hash==h.hash)return entry;
        }
    }
    entry={};entry.status=Slot::Unreadable;return entry;
}
void Recording::Block::store(const State& state){
    static_assert(std::is_trivially_copyable_v<State>);
    const auto* src=reinterpret_cast<const uint8_t*>(&state);
#ifdef __APPLE__
    // Only the unpacked initial state is kept resident. The rest mostly
    // consists of unaltered structure, trim and dormant contact histories.
    // Avoid a large allocation on the simulation stack or once per block.
    thread_local std::vector<uint8_t> buffer(sizeof(State));
    thread_local std::vector<uint8_t> scratch(compression_encode_scratch_buffer_size(COMPRESSION_LZ4_RAW));
    auto n=compression_encode_buffer(buffer.data(),buffer.size(),src,sizeof(State),scratch.data(),COMPRESSION_LZ4_RAW);
    if(n&&n<sizeof(State)){
        origin.assign(buffer.data(),buffer.data()+n);
        return;
    }
#endif
    origin.assign(src,src+sizeof(State));
}
void Recording::Block::restore(State& state)const{
    if(origin.size()==sizeof(State)){std::memcpy(&state,origin.data(),sizeof(State));return;}
#ifdef __APPLE__
    auto* out=reinterpret_cast<uint8_t*>(&state);
    auto n=compression_decode_buffer(out,sizeof(State),origin.data(),origin.size(),nullptr,COMPRESSION_LZ4_RAW);
    if(n==sizeof(State))return;
#endif
    throw std::runtime_error("Could not unpack an internal replay checkpoint");
}
Recording::Patch Recording::Patch::read(const State& state,int wheel){
    auto& w=state.wheels[wheel];
    Patch t{w.contact};
    const auto& bank=state.bridges;
    int id=telemetry::DeckPoint::plate(bank,w,110.);
    if(id>=0){
        auto y=tilt::decks[id].half.y;
        t.plate=int8_t(id);
        t.along=float(clamp(bank.pose(id).local(t.p).y,-y,y));
    }
    return t;
}
telemetry::Values Recording::initialWind(telemetry::Group group)const{
    if(!hasWind())return {};
    telemetry::Point p;
    telemetry::wind(p,start,setup,carriedMass(setup.load,start.shell.impactFrame).center);
    return p[group];
}
void Recording::begin(const Car& car) {
    blocks.clear();total=discarded=0;prints.clear();
    for(int i=0;i<4;i++)oldContact[i]=Patch::read(car.state,i);
    setup=car.spec;start=car.state;tailHash=car.hash();
}
void Recording::adjust(Car& car,const Setup& before,const Setup& after){
    auto from=SetupEdit::read(before),to=SetupEdit::read(after);
    for(unsigned i=0;i<to.size();i++)if(from[i]!=to[i]){
        SetupEdit e{0,SetupEdit::Field(i),to[i]};
        if(e.valid())edit(car,e);
    }
}
void Recording::edit(Car& car,SetupEdit e){
    e.apply(car);
    if(!total){begin(car);return;}
    // A snapshot in a save job or a retry can share even a full tail.
    if(blocks.back().use_count()>1)blocks.back()=std::make_shared<Block>(*blocks.back());
    auto& b=*blocks.back();
    e.after=b.count;
    b.edits.push_back(e);
    b.tail=sample(car);b.endSpeed=float(norm(car.state.v));
    if(b.count%poseInterval==0){
        b.poses[b.count/poseInterval]=b.tail;
        b.speed[b.count/poseInterval]=b.endSpeed;
    }
    auto point=telemetry::measure(car.state);
    for(int i=0;i<telemetry::DeckTorque;i++)b.series[i][b.count-1]=point[i];
    tailHash=car.hash();
}
void Recording::Block::advance(Car& car,int index)const{
    integrate(car,key[index]);
    for(auto& e:edits)if(e.after==uint32_t(index+1))e.apply(car);
}
void Recording::copyEdits(Car& car,const Recording& source,int step){
    for(auto e:source.blocks[step/stride]->edits)
        if(e.after==uint32_t(step%stride+1))edit(car,e);
}
void Recording::trace(const Car& car){
    const auto& a=car.state;
    if(a.tick%10)return;
    for(int i=0;i<4;++i){
        const auto& w=a.wheels[i];
        auto prev=oldContact[i],next=Patch::read(a,i);
        V p=prev.p,q=next.p;
        oldContact[i]=next;
        if(w.detached||w.load<110.||norm2(p-q)>sq(2.5))continue;
        bool snow=w.material==Surface::Snow,ice=w.material==Surface::Ice,mud=w.material==Surface::Mud;
        bool grit=w.material==Surface::Gravel||w.material==Surface::Rock;
        bool loose=grit||w.material==Surface::Grass;
        const auto& mat=material(w.material);
        double speed=abs(w.surfaceSpeed),spin=abs(w.omega*w.re-w.surfaceSpeed);
        double force=smooth(110.,4760.,w.load);
        double rubber=smooth(2700.,22700.,w.slipPower);
        double slip=max(rubber,.72*smooth(.3,4.,abs(w.sideSpeed)));
        double sheet=smooth(.04,1.66,mat.waterMM);
        if(car.spec.road.weather==Weather::Downpour&&(w.material==Surface::Wet||w.material==Surface::Water)){
            double film=telemetry::ContactWater(w).film;
            sheet=.27+.73*smooth(.85,6.6,film);
        }
        double dark=max(rubber*.89,.179*w.tire.water+.31*w.tire.dirt);
        if(mud||snow||ice||loose){
            double imprint=snow?.89:mud?.75:ice?.22:.39;
            dark=imprint*(.53+.47*force)+slip*.16;
        }
        double throwAmount=smooth(1.7,15.,speed+spin*.7+abs(w.sideSpeed)*.72)*(.32+.68*force);
        throwAmount*=max({sheet,grit?.83:snow||mud?.94:0.,ice?.14:0.,mat.wet*.33});
        double smoke=!mud&&!snow&&!ice&&!loose?slip*(1.-mat.wet)*smooth(6700.,29500.,w.slipPower):0.;
        // Record the two points in their own instantaneous deck poses.
        // Leave the emitted spray in the world and break the mark at a gap.
        if(prev.plate!=next.plate||norm2(p-q)<sq(.012))dark=0.;
        if(max({dark,throwAmount,smoke})<.03)continue;
        auto tangent=a.body.r*heading(w.angle);
        double along=clamp(w.surfaceSpeed-w.omega*w.re,-21.,21.);
        V lateral=arch::near(car.spec.road,q,.5)?unit(cross(w.normal,tangent),left(tangent)):left(tangent);
        V scatter=tangent*(along*.43-w.surfaceSpeed*.16)+lateral*
            (side(i)*min(3.,.35+.092*speed)-.6*w.sideSpeed);
        prints.push_back({p,q,scatter,sat(dark),.164+.064*force,throwAmount,smoke,a.tick,w.material,next.plate,i,prev.along,next.along});
    }

}
void Recording::recordTimed(Car& car,const Recording& source,int step,int readAt,Channel channel){
    if(step<0||step>=source.size()||readAt<0||readAt>=source.size())
        throw std::out_of_range("Missing replay input");
    // Preserve all flags from the destination tick, including one-shot
    // events and private version bits. Only continuous commands move.
    auto u=source.blocks[step/stride]->key[step%stride];
    auto& from=source.blocks[readAt/stride]->key[readAt%stride];
    if(channel==Channel::Steering)u.steer=from.steer;
    else{u.power=from.power;u.brake=from.brake;}
    record(car,u);
    copyEdits(car,source,step);
}
void Recording::recordVariant(Car& car,const Recording& source,int t,uint32_t mask,bool set,uint32_t event){
    // Keep the original shaft governor and brake blend across a resumed
    // old drive, including a change part-way through a block.
    if(t<0||t>=source.size())throw std::out_of_range("Missing replay input");
    auto u=source.blocks[t/stride]->key[t%stride];
    mask&=Controls::NoTC|Controls::NoABS|Controls::NoESC|Controls::Coast|Controls::Chill;
    u.flags=(u.flags&~mask)|(set?mask:0u)|(event&Controls::failures);
    record(car,u);
    copyEdits(car,source,t);
}
void Recording::record(Car& car,Controls u){
    if(blocks.empty()||blocks.back()->count==stride){
        if(blocks.size()==maxBlocks){
            blocks.pop_front();discarded+=stride;total-=stride;
            blocks.front()->restore(start);
            setup=*blocks.front()->configuration;
            while(!prints.empty()&&prints.front().tick<=start.tick)prints.pop_front();
            // The first retained segment starts at the new checkpoint,
            // even if a replay was branched between the 50 Hz samples.
            if(start.tick%10)for(auto& print:prints){
                if(print.tick>start.tick+10-start.tick%10)break;
                auto prev=Patch::read(start,print.wheel);
                print.a=prev.p;print.alongA=prev.along;
                if(print.plate!=prev.plate||norm2(print.b-print.a)<sq(.012))print.darkness=0.;
            }
        }
        if(blocks.empty())start=car.state;
        auto configuration=blocks.empty()||!blocks.back()->edits.empty()?
            std::make_shared<const Setup>(car.spec):blocks.back()->configuration;
        blocks.push_back(std::make_shared<Block>());
        blocks.back()->configuration=std::move(configuration);
        blocks.back()->store(car.state);
        blocks.back()->contact=oldContact;
        blocks.back()->poses[0]=sample(car);
        blocks.back()->speed[0]=float(norm(car.state.v));
    }else if(blocks.back().use_count()>1){
        blocks.back()=std::make_shared<Block>(*blocks.back());
    }
    auto& b=*blocks.back();
    if(b.trigger==-1){
        if(u.power>.04||u.brake>.04||u.park>.1||u.flags&(Controls::closures|Controls::failures))b.trigger=b.count;
        else if(norm2(car.state.v)>.24*.24)b.trigger=-2;
    }
    b.key[b.count++]=u;total++;
    auto previous=car.state.body.p;
    integrate(car,u);tailHash=0;trace(car);
    b.tail=sample(car);
    b.endSpeed=float(norm(car.state.v));
    if(b.count%poseInterval==0){
        b.poses[b.count/poseInterval]=b.tail;
        b.speed[b.count/poseInterval]=b.endSpeed;
    }
    b.meters+=norm(car.state.body.p-previous);
    b.high=max(b.high,car.state.body.p.z);
    b.fast=max(b.fast,max(b.speed[0],b.endSpeed)*3.6f);
    auto point=telemetry::measure(car.state);
    bool unloaded=true;
    for(int i=0;i<4;i++){
        b.load=max(b.load,point[telemetry::Load][i]);
        b.slip=max(b.slip,abs(point[telemetry::Spin][i]));
        if(point[telemetry::Load][i]>.001f||car.state.wheels[i].detached)unloaded=false;
    }
    b.airborne+=unloaded;
    b.seat=max(b.seat,point[telemetry::Seat][3]);
    b.force=max(b.force,point[telemetry::Strike][0]);
    if(b.trigger==-1&&b.force>0.)b.trigger=-2;
    for(int i=0;i<telemetry::DeckTorque;i++)b.series[i][b.count-1]=point[i];
    if(car.state.bridges.touched&&tilt::bounds(car.state.body.p,5.)){
        if(b.decks.empty())b.decks.resize(int(telemetry::Rut)-int(telemetry::DeckTorque));
        for(int i=telemetry::DeckTorque;i<telemetry::Rut;i++)
            b.decks[i-telemetry::DeckTorque][b.count-1]=point[i];
    }
    if(car.state.bundles.touched){
        if(b.tires.empty())b.tires.resize(int(telemetry::Squeeze)-int(telemetry::StackTravel));
        for(int i=telemetry::StackTravel;i<telemetry::Squeeze;i++)
            b.tires[i-telemetry::StackTravel][b.count-1]=point[i];
    }
    const auto& driven=car.state.driven;
    if(b.firstTarget<0)for(int j=0;j<driven.count;j++)if(driven.faces[j].impulse>0.){
        b.firstTarget=driven.ids[j];break;
    }
    if(car.state.drums.used){
        if(b.belts.empty())b.belts.resize(telemetry::Flow-telemetry::BeltSpeed);
        for(int i=telemetry::BeltSpeed;i<telemetry::Flow;i++)
            b.belts[i-telemetry::BeltSpeed][b.count-1]=point[i];
    }
    if(hasWind()){
        telemetry::wind(point,car.state,car.spec,car.sprung.center);
        if(point[telemetry::Flow]!=telemetry::Values{}){
            if(b.wind.empty())b.wind.resize(telemetry::Count-telemetry::Flow);
            for(int i=telemetry::Flow;i<telemetry::Count;i++)b.wind[i-telemetry::Flow][b.count-1]=point[i];
        }
    }
    if(point[telemetry::Squeeze]!=telemetry::Values{}){
        if(b.targets.empty())b.targets.resize(1);
        b.targets.front()[b.count-1]=point[telemetry::Squeeze];
    }
    if(point[telemetry::Rolling]!=telemetry::Values{}){
        if(b.ruts.empty())b.ruts.resize(int(telemetry::StackTravel)-int(telemetry::Rut));
        for(int i=telemetry::Rut;i<telemetry::StackTravel;i++)
            b.ruts[i-telemetry::Rut][b.count-1]=point[i];
    }
}
bool Recording::prefix(int target,Car& c,Recording& dst)const{
    if(target<0||target>=total||this==&dst)return false;
    int count=target/stride;
    int from=count*stride;
    seek(c,from);
    dst.blocks.assign(blocks.begin(),blocks.begin()+count);
    dst.total=from;dst.discarded=discarded;
    dst.start=start;dst.setup=setup;
    dst.prints.clear();
    dst.oldContact=blocks[count]->contact;
    dst.tailHash=c.hash();
    return true;
}
void Recording::copyTracks(const Recording& parent,uint64_t lastTick){
    if(&parent==this)return;
    auto last=std::upper_bound(parent.prints.begin(),parent.prints.end(),lastTick,
        [](uint64_t t,const Trail& entry){return t<entry.tick;});
    prints.assign(parent.prints.begin(),last);
}
std::shared_ptr<Recording> Recording::fileSnapshot()const{
    auto r=std::make_shared<Recording>();
    r->setup=setup;r->start=start;r->blocks=blocks;r->tailHash=tailHash;
    r->oldContact=oldContact;r->total=total;r->discarded=discarded;
    return r;
}
Recording::Pending Recording::clipTail(int ticks)const{
    if(ticks<=0||blocks.empty())return {};
    // The first sample is an existing checkpoint, at most 249 ticks
    // early. A later write by the owner forks just the last block.
    int first=max(0,total-ticks)/stride;
    std::vector<std::shared_ptr<Block>> keep(blocks.begin()+first,blocks.end());
    return [keep=std::move(keep)]{
        auto clip=std::make_unique<Recording>();
        clip->setup=*keep.front()->configuration;
        clip->blocks.assign(keep.begin(),keep.end());
        for(auto& block:keep)clip->total+=block->count;
        keep.front()->restore(clip->start);
        clip->oldContact=keep.front()->contact;
        return clip;
    };
}
void Recording::window(double from,double through,Recording& result)const{
    result.blocks.clear();result.prints.clear();result.total=result.discarded=0;
    result.tailHash=0;result.setup=setup;
    if(blocks.empty()){result.start=start;return;}
    auto index=[&](double t){
        double block=(t-initial().clock)/(stride*spec::tick);
        return size_t(clamp(block,0.,double(blocks.size()-1)));
    };
    size_t i=index(from),last=max(i,index(through));
    result.discarded=discarded+int(i)*stride;
    for(;i<=last;i++){
        result.blocks.push_back(blocks[i]);
        result.total+=blocks[i]->count;
    }
    result.blocks.front()->restore(result.start);
    result.setup=*result.blocks.front()->configuration;
    for(auto& q:prints)if(q.tick>result.start.tick&&q.tick<=result.start.tick+result.total)result.prints.push_back(q);
    for(int k=0;k<4;k++)result.oldContact[k]=Patch::read(result.start,k);
}
void Recording::seek(Car& c,int t)const {
    t=clamp(t,0,total);
    size_t i=blocks.empty()?0:min(size_t(t/stride),blocks.size()-1);
    c.spec=i?*blocks[i]->configuration:setup;
    if(i==0)c.state=start;else blocks[i]->restore(c.state);
    c.massMask=c.state.shell.impactFrame.moving;
    c.sprung=carriedMass(c.spec.load,c.state.shell.impactFrame);
    for(int k=0;k<t-int(i)*stride;k++)blocks[i]->advance(c,k);
}
void Recording::play(Car& c,int t)const {
    if(t>=0&&t<total)blocks[t/stride]->advance(c,t%stride);
}
int Recording::verify()const{
    auto expected=std::make_unique<State>();
    auto ptr=std::make_unique<Car>();auto& c=*ptr;
    seek(c,0);
    for(int t=0;t<total;t++){
        if(t%stride==0){
            blocks[t/stride]->restore(*expected);
            if(!(c.state==*expected))return t;
        }
        play(c,t);
    }
    return tailHash&&c.hash()!=tailHash?total:-1;
}
bool Recording::save(const fs::path& path,const library::Card* card)const{
    if(card&&!card->valid())return false;
    wire::Configuration encoded(setup);
    if(!encoded.track.valid()||(encoded.track.enabled&&!archOpen(setup.road)))return false;
    fs::path temp=path;temp+=".new";
    std::error_code ec;
    if(fs::is_symlink(temp,ec))return false;
    std::ofstream file(temp,std::ios::binary|std::ios::trunc);
    if(!file)return false;
    FileHeader hdr{recordingID,card?bookVersion:recordingVersion,fixedState,uint32_t(total),0};
    if(soil::uses(encoded.track)){
        hdr.revision=card?looseBook:looseVersion;
        hdr.bytes=soilState;
    }else if(encoded.track.enabled)hdr.revision=card?laneBook:laneVersion;
    if(initial().bundles.touched)hdr.bytes=stackState;
    if(initial().driven.count)hdr.bytes=drivenState;
    if(initial().posts.count)hdr.bytes=postState;
    if(initial().shuttles.used)hdr.bytes=shuttleState;
    if(initial().drums.used)hdr.bytes=sizeof(State);
    auto c=std::make_unique<Car>();seek(*c,total);
    uint64_t final=c->hash();
    std::vector<SetupEdit> edits;
    for(size_t i=0;i<blocks.size();++i)for(auto e:blocks[i]->edits){
        e.after+=uint32_t(i*stride);edits.push_back(e);
    }
    if(edits.size()>limit())return false;
    auto editBytes=edits.size()*sizeof(SetupEdit);
    hdr.hash=encoded.hash();hdr.hash=digest(&initial(),hdr.bytes,hdr.hash);
    hdr.hash=digest(&final,sizeof(final),hdr.hash);
    for(auto& b:blocks)hdr.hash=digest(b->key.data(),sizeof(Controls)*b->count,hdr.hash);
    if(editBytes)hdr.hash=digest(edits.data(),editBytes,hdr.hash);
    if(card)hdr.hash=digest(card,sizeof(*card),hdr.hash);
    hdr.revision+=editBytes?liveSetup:bodyPulse;
    put(file,hdr);
    if(editBytes)put(file,uint32_t(edits.size()));
    if(card)put(file,*card);
    file.write(reinterpret_cast<const char*>(&encoded),encoded.bytes());
    file.write(reinterpret_cast<const char*>(&initial()),hdr.bytes);put(file,final);
    for(auto& b:blocks)file.write(reinterpret_cast<const char*>(b->key.data()),sizeof(Controls)*b->count);
    if(editBytes)file.write(reinterpret_cast<const char*>(edits.data()),editBytes);
    return publish(file,temp,path);
}
bool Recording::load(const fs::path& path,library::Progress* progress,library::Slot* info,const Observer& observe){
    std::error_code ec;
    if(!fs::is_regular_file(path,ec)||fs::is_symlink(path,ec))return false;
    std::ifstream file(path,std::ios::binary);
    FileHeader h{};auto rec=std::make_unique<Recording>();auto& fresh=*rec;
    library::Slot entry;
    Playback playback;
    if(!readHeader(file,h,entry,playback))return false;
    if(progress){progress->total=int(h.count);if(!progress->next(0))return false;}
    uint64_t final=0;
    wire::Configuration encoded;
    if(!file.read(reinterpret_cast<char*>(&encoded),wire::Configuration::size(extended(h)))||
       !encoded.track.valid()||bool(encoded.track.enabled)!=extended(h)||soil::uses(encoded.track)!=soft(h)||
       !file.read(reinterpret_cast<char*>(&fresh.start),h.bytes)||!get(file,final))return false;
    encoded.apply(fresh.setup);
    if((h.bytes==sizeof(State))!=bool(fresh.start.drums.used))return false;
    if(h.bytes<=shuttleState&&(h.bytes==shuttleState)!=bool(fresh.start.shuttles.used))return false;
    if(h.bytes<=postState&&(h.bytes==postState)!=bool(fresh.start.posts.count))return false;
    if(h.bytes<=drivenState&&(h.bytes==drivenState)!=bool(fresh.start.driven.count))return false;
    if(h.bytes<=stackState&&(h.bytes==stackState)!=bool(fresh.start.bundles.touched))return false;
    std::vector<Controls> keys(h.count);
    if(!file.read(reinterpret_cast<char*>(keys.data()),sizeof(Controls)*h.count))return false;
    std::vector<SetupEdit> edits(playback.edits);
    auto editBytes=edits.size()*sizeof(SetupEdit);
    if(editBytes&&!file.read(reinterpret_cast<char*>(edits.data()),editBytes))return false;
    uint32_t prior=0;
    for(auto& e:edits){
        if(!e.after||e.after<prior||e.after>h.count||!e.valid())return false;
        prior=e.after;
    }
    uint64_t hash=encoded.hash();hash=digest(&fresh.start,h.bytes,hash);
    hash=digest(&final,sizeof(final),hash);hash=digest(keys.data(),keys.size()*sizeof(Controls),hash);
    if(editBytes)hash=digest(edits.data(),editBytes,hash);
    if(cardFile(h))hash=digest(&entry.info,sizeof(entry.info),hash);
    if(h.hash!=hash || file.peek()!=EOF)return false;
    if(h.bytes==offsetof(State,bridges)&&archOpen(fresh.setup.road))fresh.start.bridges.closed=1;
    if(h.bytes==offsetof(State,markers)){
        // Input-only recordings must replay on the terrain they used.
        auto& layout=fresh.setup.road.layout;
        if(testSite(fresh.setup.road)&&!adjustable(fresh.setup.road))layout=Fixture::Original;
        if(curbFree(fresh.setup.road))layout=Fixture::OriginalKerbFree;
    }
    auto ptr=std::make_unique<Car>();auto& c=*ptr;c.spec=fresh.setup;c.state=fresh.start;
    if(!reasonable(c))return false;
    c.sprung=carriedMass(c.spec.load,c.state.shell.impactFrame);
    c.massMask=c.state.shell.impactFrame.moving;
    for(int i=0;i<4;i++)fresh.oldContact[i]=Patch::read(c.state,i);
    if(observe)observe(c,0);
    auto change=edits.begin();
    for(auto u:keys){
        if(progress&&!progress->next(fresh.size()))return false;
        if(!(abs(u.steer)<=1&&u.brake>=0&&u.brake<=1&&u.power>=0&&u.power<=1&&
            u.park>=0&&u.park<=1&&u.gear>=-1&&u.gear<=1))return false;
        u.flags|=playback.flags;
        fresh.record(c,u);
        while(change!=edits.end()&&change->after==uint32_t(fresh.size()))fresh.edit(c,*change++);
        if(!c.healthy())return false;
        if(observe)observe(c,fresh.size());
    }
    if(c.hash()!=final||(progress&&progress->cancel.load()))return false;
    if(progress)progress->done=int(h.count);
    if(info)*info=entry;
    fresh.tailHash=final;*this=std::move(fresh);return true;
}
bool Recording::writeChannels(const fs::path& path,telemetry::Group group,int first,int last,library::Progress* progress,
                              const Recording* saved,int offset)const{
    if(group<0||group>=telemetry::Count||first<0||last>size()||last<first)return false;
    fs::path temp=path;temp+=".new";
    std::ofstream out(temp);
    if(!out)return false;
    auto& s=telemetry::scales[group];
    out<<"replay_tick,replay_s,drive_tick,drive_s";
    for(auto header:s.labels)out<<",\""<<header<<" ("<<s.unit<<")\"";
    if(saved){
        out<<",saved_tick";
        for(auto header:s.labels)out<<",\"Saved "<<header<<" ("<<s.unit<<")\"";
    }
    out<<std::setprecision(10)<<'\n';
    if(progress)progress->total=last-first+1;
    for(int k=first;k<=last;k++){
        if(progress&&!progress->next(k-first)){out.close();std::error_code e;fs::remove(temp,e);return false;}
        out<<k<<','<<k*spec::tick<<','<<initial().tick+k<<','<<initial().clock+k*spec::tick;
        for(float value:channels(k,group))out<<','<<value;
        if(saved){
            if(k+offset>=0&&k+offset<=saved->size()){
                out<<','<<k+offset;
                for(float value:saved->channels(k+offset,group))out<<','<<value;
            }else out<<",,,,,";
        }
        out<<'\n';
    }
    return publish(out,temp,path);
}
bool Recording::writeCSV(const fs::path& path,library::Progress* progress)const{
    fs::path temp=path;temp+=".new";
    std::ofstream out(temp);
    if(!out)return false;
    out<<std::setprecision(11)<<"tick,t_s,x_m,y_m,z_m,v_kmh,heading_rad,yaw_rad_s,steer,power,brake,gear,rack_Nm,dc_kW,soc,pack_C,TC,ABS,ESC,cut,crush_J,hit_N";
    for(int i=0;i<4;i++)for(auto label:{"Fz_N","Fx_N","Fy_N","Mz_Nm","travel_m","angle_deg","camber_deg","slip","alpha_rad","inner_C","center_C","outer_C","kPa","disc_C","tie_mm","spin_rad_s","link_N","drive_Nm","brake_Nm","surface"})
        out<<','<<wheelName(i)<<'_'<<label;
    const bool squeeze=hasSqueeze();
    if(squeeze)out<<",target_mass_pct,ball_squeeze_mm,drum_squeeze_mm,pin_squeeze_mm,body_peak_mm";
    const bool belts=hasBelts();
    if(belts)out<<",belt_FL_kmh,belt_FR_kmh,belt_RL_kmh,belt_RR_kmh,belt_FL_kJ,belt_FR_kJ,belt_RL_kJ,belt_RR_kJ";
    const bool fans=hasWind();
    if(fans)out<<",outlet_mps,front_air_mps,rear_air_mps,mean_air_mps,fan_x_kN,fan_y_kN,fan_z_kN,fan_total_kN,fan_roll_Nm,fan_pitch_Nm,fan_yaw_Nm,fan_total_Nm";
    const bool rubber=hasStacks();
    if(rubber)out<<",stack_lower_mm,stack_middle_mm,stack_upper_mm,stack_shear_mm,stack_net_J,stack_stored_J,stack_damping_J,stack_stop_J";
    const bool soft=soil::uses(setup.road.track);
    if(soft){
        for(int i=0;i<4;i++)for(auto label:{"rut_mm","packed_pct","rolling_pct"})
            out<<','<<wheelName(i)<<'_'<<label;
        out<<",deepest_mm,bank_mm,settled_L";
    }
    out<<'\n';
    auto ptr=std::make_unique<Car>();auto& c=*ptr;
    seek(c,0);auto& a=c.state;
    if(progress)progress->total=total+1;
    for(int k=0;k<=total;k++){
        if(progress&&!progress->next(k)){out.close();std::error_code e;fs::remove(temp,e);return false;}
        if(k%5==0||k==total||a.shell.contact>0||a.driven.count){
            out<<a.tick<<','<<a.clock<<','<<a.body.p.x<<','<<a.body.p.y<<','<<a.body.p.z<<','<<c.speed()*3.6<<','<<angle(a.body.r.a)<<','<<a.w.z<<','<<a.inputs.steer<<','<<a.inputs.power<<','<<a.inputs.brake<<','<<a.inputs.gear<<','<<a.rack.torque<<','<<a.ev.dc*.001<<','<<a.ev.soc<<','<<a.ev.pack<<','<<a.ev.traction<<','<<a.ev.antilock<<','<<a.ev.stability<<','<<a.ev.cut<<','<<a.shell.crushWork<<','<<a.shell.contact;
            for(auto& w:a.wheels)out<<','<<w.load<<','<<w.fx<<','<<w.fy<<','<<w.align<<','<<w.q<<','<<w.angle/deg<<','<<w.camber/deg<<','<<w.slip<<','<<w.alpha<<','<<w.tire.band[0].skin<<','<<w.tire.band[1].skin<<','<<w.tire.band[2].skin<<','<<w.tire.kPa<<','<<w.brake.rotor<<','<<w.damage.tie*1000<<','<<w.omega<<','<<w.damage.peak<<','<<w.drive<<','<<w.brake.actual<<','<<int(w.material);
            if(squeeze){
                out<<','<<c.spec.road.objectWeight();
                for(auto value:channels(k,telemetry::Squeeze))out<<','<<value;
            }
            if(belts)for(auto group:{telemetry::BeltSpeed,telemetry::BeltEnergy})
                for(auto value:channels(k,group))out<<','<<value;
            if(fans)for(auto group:{telemetry::Flow,telemetry::WindForce,telemetry::WindMoment})
                for(auto value:channels(k,group))out<<','<<value;
            if(rubber){
                const bundles::Reading r(a.bundles);
                out<<','<<1000.*r.lower<<','<<1000.*r.middle<<','<<1000.*r.upper<<','<<1000.*r.shear
                   <<','<<r.work<<','<<r.stored<<','<<r.damping<<','<<r.stops;
            }
            if(soft){
                auto& s=a.soil;
                for(auto& t:s.tires)out<<','<<1000.*t.depth<<','<<100.*t.packing<<','<<100.*t.loss;
                out<<','<<s.deepest*soil::quantum*1000.<<','<<s.highest*soil::quantum*1000.<<','<<s.settledLitres();
            }
            out<<'\n';
        }
        if(k<total)play(c,k);
    }
    return publish(out,temp,path);
}
void Ghost::add(const Car& car,int ticks){
    if(ticks%interval==0&&frames.size()<30001)frames.push_back(sample(car));
    seconds=ticks*spec::tick;
}
PoseSample Ghost::at(double s)const{
    if(empty())return {};
    double t=clamp(s/(interval*spec::tick),0.,double(frames.size()-1));
    size_t k=size_t(t);return blend(frames[k],frames[min(k+1,frames.size()-1)],t-k);
}
bool Ghost::save(const fs::path& path)const{
    if(frames.empty())return false;
    fs::path temp=path;temp+=".new";
    std::ofstream file(temp,std::ios::binary|std::ios::trunc);
    size_t n=sizeof(PoseSample)*frames.size();
    uint64_t hash=digest(frames.data(),n,digest(&seconds,sizeof(seconds)));
    FileHeader h{ghostID,spec::version,sizeof(PoseSample),uint32_t(frames.size()),hash};
    put(file,h);put(file,seconds);
    file.write(reinterpret_cast<const char*>(frames.data()),n);
    return publish(file,temp,path);
}
bool Ghost::load(const fs::path& path){
    std::ifstream file(path,std::ios::binary);
    FileHeader h;Ghost g;
    if(!get(file,h)||h.magic!=ghostID||h.revision!=spec::version||h.bytes!=sizeof(PoseSample)||!h.count||h.count>30001||!get(file,g.seconds))return false;
    g.frames.resize(h.count);size_t n=sizeof(PoseSample)*h.count;
    if(!file.read(reinterpret_cast<char*>(g.frames.data()),n))return false;
    if(digest(g.frames.data(),n,digest(&g.seconds,sizeof(g.seconds)))!=h.hash||file.peek()!=EOF)return false;
    *this=std::move(g);return true;
}
}
