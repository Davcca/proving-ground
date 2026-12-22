#include "library.hpp"
#include "series.hpp"
#include "replay.hpp"
#include <chrono>
#include <cstddef>
namespace pg {
namespace library {
bool Card::valid()const{
    if(seal!=digest(this,offsetof(Card,seal)))return false;
    if(label.loc>=Location::Count||label.trial< -1||label.trial>=series::count||
       label.gear< -1||label.gear>1||date<0||date>32503680000ll)return false;
    for(double number:{speed,km,load,acceleration,slip,contact,air,height})
        if(!(number>=0.&&number<1.e9))return false;
    for(auto& q:path)
        if(!(abs(q.x)<1.e7&&abs(q.y)<1.e7&&abs(q.z)<1.e7&&q.speed>=0&&q.speed<2.e3))return false;
    return true;
}
fs::path file(const fs::path& data,int index,bool previous){
    if(data.empty()||index<0||index>=slots)return {};
    std::string name=(index?"drive-"+std::to_string(index):"last")+"-"+std::to_string(spec::version)+".pgr";
    if(previous)return data/"Drives"/"Previous"/name;
    return index?data/"Drives"/name:data/name;
}
bool any(const fs::path& data){
    if(data.empty())return false;
    std::error_code e;
    for(int i=0;i<slots;i++)for(bool old:{false,true})
        if(fs::is_regular_file(file(data,i,old),e))return true;
    return false;
}
bool store(const Recording& drive,Label label,const fs::path& data,int index){
    auto path=file(data,index);
    if(path.empty())return false;
    auto card=drive.preview(label);
    if(!card.valid())return false;
    std::error_code ec;
    fs::create_directories(path.parent_path(),ec);
    if(ec)return false;
    // Keep an independent previous generation. Never remove the current
    // file to make room for a candidate that might fail to write.
    bool present=fs::exists(path,ec);
    if(ec||fs::is_symlink(path,ec)||(present&&!fs::is_regular_file(path,ec)))return false;
    auto pending=path;pending+=".pending";
    auto old=file(data,index,true),copy=old;copy+=".new";
    if(fs::is_symlink(pending,ec)||fs::is_symlink(copy,ec))return false;
    if(!drive.save(pending,&card))return false;
    bool keep=present&&describe(path,true).good();
    if(keep){
        fs::create_directories(old.parent_path(),ec);
        if(ec||!fs::copy_file(path,copy,fs::copy_options::overwrite_existing,ec)){
            fs::remove(pending,ec);return false;
        }
        // Both candidate files exist. The primary is still in place
        // until its atomic replacement, even on a full disk.
        fs::rename(copy,old,ec);
        if(ec){fs::remove(pending,ec);return false;}
    }
    fs::rename(pending,path,ec);
    if(ec){fs::remove(pending,ec);return false;}
    return true;
}
} // namespace library

Controls Recording::applied(int step)const{
    if(step<0||step>=size())return initial().inputs;
    auto u=blocks[step/stride]->key[step%stride];
    u.flags&=0x1ffffu|Controls::failures; // Driver commands and faults, never replay metadata.
    return u;
}
int Recording::firstDrive()const{
    // Do not skip rolling starts, a slope roll or a collision just to
    // eliminate the time the player spent parked before setting off.
    if(norm2(initial().v)>.24*.24)return 0;
    for(int i=0;i<int(blocks.size());i++){
        const int trigger=blocks[i]->trigger;
        if(trigger==-2)return 0;
        if(trigger>=0)return i*stride+trigger;
    }
    return 0;
}

PoseSample Recording::poseAt(int t)const{
    if(blocks.empty()){
        auto car=std::make_unique<Car>();seek(*car,0);return sample(*car);
    }
    t=clamp(t,0,total);
    int index=min(t/stride,int(blocks.size())-1);
    auto& block=*blocks[index];
    int k=t-index*stride,frame=k/poseInterval;
    auto& a=block.poses[frame];
    if(k==block.count)return block.tail;
    if(k%poseInterval==0)return a;
    int end=min(block.count,(frame+1)*poseInterval);
    auto& b=end==block.count?block.tail:block.poses[frame+1];
    return blend(a,b,double(k%poseInterval)/(end-frame*poseInterval));
}
double Recording::speedAt(int t)const{
    if(blocks.empty())return norm(start.v);
    t=clamp(t,0,total);
    int index=min(t/stride,int(blocks.size())-1);
    auto& block=*blocks[index];
    int k=t-index*stride,frame=k/poseInterval;
    if(k==block.count)return block.endSpeed;
    if(k%poseInterval==0)return block.speed[frame];
    int end=min(block.count,(frame+1)*poseInterval);
    return mix(double(block.speed[frame]),double(end==block.count?block.endSpeed:block.speed[frame+1]),
               double(k%poseInterval)/(end-frame*poseInterval));
}
library::Card Recording::preview(library::Label label)const{
    library::Card card;
    card.label=label;
    using namespace std::chrono;
    card.date=duration_cast<seconds>(system_clock::now().time_since_epoch()).count();
    double length=0.,height=initial().body.p.z;
    int airborne=0;
    for(auto& ptr:blocks){
        auto& b=*ptr;
        length+=b.meters;
        height=max(height,b.high);
        airborne+=b.airborne;
        card.speed=max(card.speed,b.fast);
        card.load=max(card.load,b.load);
        card.slip=max(card.slip,b.slip);
        card.acceleration=max(card.acceleration,b.seat);
        card.contact=max(card.contact,b.force);
    }
    card.air=float(airborne*spec::tick);
    card.km=float(length*.001);
    card.height=float(height-initial().body.p.z);
    const int n=library::samples-1;
    auto blank=blocks.empty()?poseAt(0):PoseSample{};
    for(int j=0;j<=n;j++){
        int tick=(j*size()+n/2)/n;
        auto frame=blocks.empty()?blank:poseAt(tick);
        auto p=frame.pose.p;
        card.path[j]={float(p.x),float(p.y),float(p.z),float(speedAt(tick)*3.6)};
    }
    card.seal=digest(&card,offsetof(library::Card,seal));
    return card;
}
} // namespace pg
