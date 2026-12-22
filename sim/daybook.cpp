#include "days.hpp"
#include "replay.hpp"
#include "crash.hpp"
#include <fstream>

namespace pg::days {
namespace {
constexpr uint32_t magic=0x59414450,format=1;
struct Header {
    uint32_t tag=magic,version=format,revision=spec::version,index=0,bytes=0,startBytes=0;
    Sheet best{},session{};
};
static_assert(std::is_trivially_copyable_v<Header>);
fs::path location(const fs::path& dir,int id){
    return dir/(std::string("test-day-")+plan(id).key+"-v1.dat");
}
bool read(Entry& into,const fs::path& file,int id){
    std::error_code e;
    if(!fs::is_regular_file(file,e)||fs::is_symlink(file,e))return false;
    std::ifstream in(file,std::ios::binary);
    Header h{};
    if(!in.read(reinterpret_cast<char*>(&h),sizeof(h))||
       h.tag!=magic||h.version!=format||h.index!=uint32_t(id)||h.bytes!=sizeof(h)||
       h.revision!=spec::version||(h.startBytes&&h.startBytes!=fixedState&&h.startBytes!=offsetof(State,bridges)))return false;
    uint64_t hash=digest(&h,sizeof(h)),stored=0;
    std::shared_ptr<Car> c;
    if(h.startBytes){
        if(h.session.done<=0||h.session.done>=stages)return false;
        c=std::make_shared<Car>(plan(id).car(h.session.done,h.session.service>=0));
        if(!in.read(reinterpret_cast<char*>(&c->state),h.startBytes))return false;
        hash=digest(&c->state,h.startBytes,hash);
    }
    if(!in.read(reinterpret_cast<char*>(&stored),sizeof(stored))||hash!=stored||in.peek()!=EOF||
       !h.best.valid(id)||(h.best.done&&h.best.done!=stages)||
       !h.session.valid(id)||h.session.done>=stages||bool(h.session.done)!=bool(c))return false;
    if(c){
        // Recreate the prescribed setup. Only a staged car may resume,
        // never an arbitrary pose or a former player's free-drive setup.
        if(!Recording::acceptable(*c))return false;
        const auto& t=plan(id).task(h.session.done);
        auto& a=c->state;
        c->massMask=a.shell.impactFrame.moving;
        c->sprung=carriedMass(c->spec.load,a.shell.impactFrame);
        if(!a.tick||a.tick>5000000u||gap(c->frame().p,t.spawn.p)>.005||
           abs(norm(a.v)-t.speed)>.0005||a.markers.count||a.bridges!=tilt::Bank{}||a.trolley.enabled()||Day::needsService(*c))return false;
    }
    into={h.best,h.session,std::move(c)};
    return true;
}
bool writeFile(const Entry& from,const fs::path& file,int id){
    if(!from.best.valid(id)||!from.session.valid(id)||from.session.done>=stages||
       (from.best.done&&from.best.done!=stages)||bool(from.start)!=bool(from.session.done))return false;
    Header h{};h.index=uint32_t(id);h.bytes=sizeof(h);
    h.best=from.best;h.session=from.session;
    if(from.start)h.startBytes=fixedState;
    auto hash=digest(&h,sizeof(h));
    auto temp=fs::path(file.string()+".new");
    auto backup=fs::path(file.string()+".bak");
    std::error_code ec;
    if(fs::is_symlink(temp,ec)||fs::is_symlink(file,ec)||fs::is_symlink(backup,ec))return false;
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    if(!out.write(reinterpret_cast<const char*>(&h),sizeof(h)))return false;
    if(from.start){
        auto& state=from.start->state;
        out.write(reinterpret_cast<const char*>(&state),h.startBytes);
        hash=digest(&state,h.startBytes,hash);
    }
    out.write(reinterpret_cast<const char*>(&hash),sizeof(hash));
    out.close();
    Entry check;
    if(!out||!read(check,temp,id)||(from.start&&check.start->hash()!=from.start->hash()))return false;
    // Keep a known-good prior stage if a write is interrupted. Never
    // replace a healthy backup with a corrupt original.
    if(read(check,file,id)){
        auto extra=fs::path(backup.string()+".new");
        if(fs::is_symlink(extra,ec))return false;
        fs::copy_file(file,extra,fs::copy_options::overwrite_existing,ec);
        if(ec)return false;
        fs::rename(extra,backup,ec);
        if(ec)return false;
    }
    fs::rename(temp,file,ec);return !ec;
}
}
bool Entry::load(const fs::path& dir,int id){
    if(dir.empty()||id<0||id>=count)return false;
    auto file=location(dir,id);
    if(read(*this,file,id))return true;
    if(!read(*this,file.string()+".bak",id))return false;
    recovered=true;return true;
}
bool Entry::write(const fs::path& dir,int id){
    if(id<0||id>=count)return false;
    changed=!dir.empty()&&!writeFile(*this,location(dir,id),id);
    if(!changed)recovered=false;
    return !changed;
}
void Book::load(const fs::path& data){
    for(int id=0;id<count;id++)entries[id].load(data,id);
}
} // namespace pg::days
