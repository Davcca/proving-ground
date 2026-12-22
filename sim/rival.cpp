#include "rival.hpp"
#include "timber.hpp"
#include <fstream>

namespace pg::alpine {
namespace fs=std::filesystem;
namespace {
constexpr double axis=32760.,rad=8192.;
int16_t packed(double x){return int16_t(std::lround(clamp(x,-32767.,32767.)));}
V direction(const int16_t* v){return V{double(v[0]),double(v[1]),double(v[2])}/axis;}
Picture point(const Picture& a,const Picture& b,double t){
    return {blend(a.car,b.car,t),mix(a.power,b.power,t),mix(a.brake,b.brake,t),t<.5?a.lamps:b.lamps};
}
struct Header {
    uint64_t magic,record,seal;
    double seconds;
    uint32_t trail,id,count,revision;
};
static_assert(sizeof(Header)==48);
constexpr uint64_t magic=0x315241432d4750ull;
// The efficient run may change on its own. Only sign the fastest time,
// its actual splits and all the sub-sector crossings that belong to it.
uint64_t identity(const PB& pb,bool trail,int id){
    uint64_t h=digest(&id,sizeof(id));
    h=digest(&trail,sizeof(trail),h);
    h=digest(&pb.fast.entryKmh,sizeof(double),h);
    h=digest(&pb.fast.soc,sizeof(double),h);
    for(auto g:pb.fast.gates){
        double values[]={g.seconds,g.charge,g.adjusted,g.hot,g.kmh};
        h=digest(values,sizeof(values),h);
    }
    return digest(pb.trace.data(),sizeof(pb.trace),h);
}
uint64_t check(const Header& h,const Line& line){
    Header fresh=h;fresh.seal=0;
    return digest(line.frames.data(),line.frames.size()*sizeof(Line::Frame),digest(&fresh,sizeof(fresh)));
}
size_t count(double seconds){
    // There is always an exact final pose, even for the short last step.
    return size_t(std::ceil((seconds-1.e-9)/Line::step))+1;
}
}
Picture Line::Frame::picture()const{
    PoseSample v;
    v.pose={V{double(mm[0]),double(mm[1]),double(mm[2])}*.001,ortho(direction(nose),direction(side))};
    v.velocity=speed*.005;
    for(int i=0;i<4;i++){
        v.travel[i]=travel[i]/40000.;v.angle[i]=angle[i]/rad;
        v.camber[i]=camber[i]/rad;v.spin[i]=phase[i]/rad;
    }
    return {v,power/255.,(brake&127)/127.,bool(brake&128)};
}
bool Line::Frame::valid()const{
    V a=direction(nose),b=direction(side);
    if(abs(norm2(a)-1.)>.0002||abs(norm2(b)-1.)>.0002||abs(dot(a,b))>.0002)return false;
    for(auto x:mm)if(x< -20000000||x>20000000)return false;
    for(int i=0;i<4;i++)if(abs(phase[i])>25737||abs(extra[i])>12)return false;
    return true;
}
void Line::add(const Picture& frame,const std::array<double,4>& turns){
    auto& p=frame.car;
    Frame f{};
    for(int i=0;i<3;i++){
        f.mm[i]=int32_t(std::lround(p.pose.p[i]*1000.));
        f.nose[i]=packed(p.pose.r.a[i]*axis);f.side[i]=packed(p.pose.r.b[i]*axis);
    }
    f.speed=packed(p.velocity*200.);
    f.power=uint8_t(std::lround(sat(frame.power)*255.));
    f.brake=uint8_t(std::lround(sat(frame.brake)*127.))|(frame.lamps?128:0);
    for(int i=0;i<4;i++){
        f.travel[i]=packed(p.travel[i]*40000.);f.angle[i]=packed(p.angle[i]*rad);
        f.camber[i]=packed(p.camber[i]*rad);f.phase[i]=packed(wrap(p.spin[i])*rad);
        // Keep whole revolutions. A spinning tire can cover more
        // than half a turn between two saved poses.
        if(!empty()){
            double arc=(f.phase[i]-frames.back().phase[i])/rad;
            f.extra[i]=int8_t(std::lround((turns[i]-arc)/(2.*pi)));
        }
    }
    frames.push_back(f);
}
Picture Line::at(double seconds)const{
    if(empty())return {};
    if(!(seconds>0.))return frames.front().picture();
    if(seconds>=duration||frames.size()==1)return frames.back().picture();
    size_t i=min(size_t(seconds/step),frames.size()-2);
    auto a=frames[i].picture(),b=frames[i+1].picture();
    double t=sat((seconds-i*step)/min(step,duration-i*step));
    auto p=point(a,b,t);
    for(int k=0;k<4;k++){
        double arc=b.car.spin[k]-a.car.spin[k]+2.*pi*frames[i+1].extra[k];
        p.car.spin[k]=wrap(a.car.spin[k]+t*arc);
    }
    return p;
}
bool Line::valid(const PB& pb,bool trail,bool down)const{
    if(!(duration>0.&&duration<=timeout)||duration!=pb.fast.elapsed()||frames.size()!=count(duration))return false;
    for(size_t i=0;i<frames.size();i++){
        auto& f=frames[i];
        if(!f.valid())return false;
        if(!i)continue;
        double d2=0.;
        for(int k=0;k<3;k++)d2+=sq((f.mm[k]-frames[i-1].mm[k])*.001);
        if(d2>sq(6.))return false;
    }
    // A bit-valid file from a different road, direction or time trace
    // must not steer the driver onto a different line.
    for(int i=0;i<=intervals;i++){
        double x=double(down?intervals-i:i)/intervals;
        V centre=trail?timber::road().at(timber::lead+x*timber::distance()).at:
                       pass().at(lowLine+x*distance()).at;
        auto p=at(pb.trace[i]*.001).car.pose.p;
        if(gap(p,centre)>7.||abs(p.z-centre.z)>14.)return false;
    }
    return true;
}
fs::path Line::file(const fs::path& dir,bool trail,int id){
    return dir/"Mountain ghosts"/((trail?"timber-":"north-")+std::to_string(id)+".pgl");
}
bool Line::load(const fs::path& dir,const PB& pb,bool trail,int id){
    if(dir.empty()||id<0||id>=boards||!pb.fast.elapsed()||!pb.valid(id))return false;
    auto path=file(dir,trail,id);
    std::error_code e;
    if(fs::is_symlink(path.parent_path(),e)||e||fs::is_symlink(path,e)||e)return false;
    auto n=fs::file_size(path,e);
    if(e||n!=sizeof(Header)+count(pb.fast.elapsed())*sizeof(Frame))return false;
    std::ifstream in(path,std::ios::binary);
    Header h{};
    if(!in.read(reinterpret_cast<char*>(&h),sizeof(h))||h.magic!=magic||h.revision!=3||
       h.trail!=uint32_t(trail)||h.id!=uint32_t(id)||h.seconds!=pb.fast.elapsed()||
       h.record!=identity(pb,trail,id)||h.count!=count(h.seconds)||h.count>limit)return false;
    Line l;l.duration=h.seconds;l.frames.resize(h.count);
    if(!in.read(reinterpret_cast<char*>(l.frames.data()),h.count*sizeof(Frame))||
       in.peek()!=EOF||check(h,l)!=h.seal||!l.valid(pb,trail,id%2))return false;
    *this=std::move(l);return true;
}
bool Line::save(const fs::path& dir,const PB& pb,bool trail,int id)const{
    if(dir.empty()||id<0||id>=boards||!pb.valid(id)||!valid(pb,trail,id%2))return false;
    auto path=file(dir,trail,id),temp=path;temp+=".new";
    std::error_code e;
    fs::create_directories(path.parent_path(),e);
    if(e||fs::is_symlink(path.parent_path(),e)||e||fs::is_symlink(path,e)||fs::is_symlink(temp,e))return false;
    Header h{magic,identity(pb,trail,id),0,duration,uint32_t(trail),uint32_t(id),uint32_t(frames.size()),3};
    h.seal=check(h,*this);
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    out.write(reinterpret_cast<const char*>(&h),sizeof(h));
    out.write(reinterpret_cast<const char*>(frames.data()),frames.size()*sizeof(Frame));
    out.close();
    if(!out)return false;
    fs::rename(temp,path,e);
    return !e;
}
void Race::begin(const Picture& now,const Trip& trip,const PB& pb,const fs::path& dir){
    int id=board(trip.sky,trip.down);
    auto key=identity(pb,trip.trail,id);
    stored=false;available=false;
    if(pb.fast.elapsed()){
        if(personal.empty()||key!=loaded){
            personal={};
            if(personal.load(dir,pb,trip.trail,id))loaded=key;
        }
        available=loaded==key&&!personal.empty();
    }
    recording.frames.clear();recording.frames.reserve(Line::limit);
    recording.duration=0.;
    rotation={};
    auto start=point(past,now,sat(1.-trip.seconds/spec::tick));
    recording.add(start,rotation);
    for(int k=0;k<4;k++)rotation[k]=wrap(now.car.spin[k]-start.car.spin[k]);
}
void Race::capture(const Picture& now,double since,const Trip& trip){
    if(recording.empty()||since<0.||trip.seconds<since||trip.seconds-since>spec::tick+1.e-8)return;
    std::array<double,4> d;
    for(int k=0;k<4;k++)d[k]=wrap(now.car.spin[k]-past.car.spin[k]);
    auto store=[&](double time){
        double t=sat((time-since)/spec::tick);
        auto amount=rotation;
        for(int k=0;k<4;k++){amount[k]+=d[k]*t;rotation[k]=-d[k]*t;}
        recording.add(point(past,now,t),amount);
    };
    double next=recording.frames.size()*Line::step;
    if(next<trip.seconds-1.e-9)store(next);
    if(trip.finished()){
        // The finish can be a fraction of a tick after a regular sample.
        store(trip.seconds);
        recording.duration=trip.seconds;
    }
    for(int k=0;k<4;k++)rotation[k]+=d[k];
}
void Race::update(const Car& car,Trip& trip,Log& log,bool trail,const fs::path& dir){
    bool active=trip.running();
    double since=trip.seconds;
    bool changed=trip.update(car,log,trail);
    if(changed&&!dir.empty())trip.persisted=log.save(dir,trail);
    if(!active&&!trip.running()){
        // Remember the pose immediately before a possible line crossing.
        if(car.state.body.p.y>apron-4.)past={sample(car),car.state.inputs.power,car.state.inputs.brake,car.state.stopLamps()};
        return;
    }
    Picture now{sample(car),car.state.inputs.power,car.state.inputs.brake,car.state.stopLamps()};
    int id=board(trip.sky,trip.down);
    const auto& pb=log.best[id];
    if(!active)begin(now,trip,pb,dir);
    else if(trip.running()||trip.finished())capture(now,since,trip);
    past=now;
    if(!trip.running()){
        available=false;
        if(trip.fastest&&recording.valid(pb,trail,trip.down)){
            stored=trip.persisted&&!dir.empty()&&recording.save(dir,pb,trail,id);
            personal=std::move(recording);
            loaded=identity(pb,trail,id);
        }
        recording.frames.clear();
    }
}
std::optional<Picture> Race::view(const Trip& trip)const{
    if(!available||!trip.running()||trip.seconds>personal.duration)return {};
    return personal.at(trip.seconds);
}
} // namespace pg::alpine
