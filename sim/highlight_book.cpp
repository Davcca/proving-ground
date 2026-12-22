#include "highlight_book.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
namespace pg::highlights {
namespace {
constexpr int post=350,limit=5500;
constexpr const char* heading="PG-HIGHLIGHT-1";
fs::path folder(const fs::path& data){return data/"Highlights";}
fs::path index(const fs::path& path){auto p=path;p.replace_extension(".score");return p;}
bool safe(const fs::path& p){
    std::error_code ec;
    auto q=fs::symlink_status(p,ec);
    return q.type()==fs::file_type::not_found||(!ec&&fs::is_regular_file(q));
}
bool valid(Kind k,int id){
    switch(k){
        case Diagonal:return id==6||id==9;
        case Deck:case Water:case Snow:return id>=0&&id<4;
        case Stack:return id>=0&&id<bundles::count*bundles::layers;
        case Loft:return id>=0&&id<Markers::limit;
        default:return id==-1;
    }
}
// The score identifies a particular checksummed .pgr file. A partial
// transaction cannot silently combine an old score with a new drive.
Entry read(const fs::path& path,Kind k,int copy,bool& broken){
    Entry e;
    auto at=index(path);
    std::error_code ec;
    if(!fs::exists(at,ec)){broken|=fs::exists(path,ec);return {};}
    broken=true;
    if(!safe(at)||fs::file_size(at,ec)>240||ec)return {};
    std::ifstream in(at);
    std::string info;
    uint64_t sum=0;
    if(!std::getline(in,info)||!(in>>sum)||!(in>>std::ws).eof()||digest(info.data(),info.size())!=sum)return {};
    std::istringstream parser(info);
    int id=-1;uint64_t tie=0;
    std::string tag;
    if(!(parser>>tag>>id>>e.score>>e.cue>>e.subject>>tie)||!(parser>>std::ws).eof()||
       tag!=heading||id!=int(k)||!enough(k,e.score)||!valid(k,e.subject))return {};
    e.slot=library::describe(path,true);
    if(e.slot.status!=library::Slot::Recorded||e.slot.info.seal!=tie||
       e.slot.steps>limit||e.cue<1||e.cue>e.slot.steps)return {};
    e.copy=copy;broken=false;
    return e;
}
}
fs::path location(const fs::path& data,Kind k,int copy){
    if(data.empty()||k<0||k>=Count||(copy!=0&&copy!=1))return {};
    return folder(data)/(std::string(goals[k].key)+(copy?"-b.pgr":"-a.pgr"));
}
Entry best(const fs::path& data,Kind k){
    if(data.empty()||k<0||k>=Count)return {};
    std::error_code e;
    if(fs::is_symlink(folder(data),e))return {};
    bool badA=false,badB=false;
    auto a=read(location(data,k,0),k,0,badA);
    auto b=read(location(data,k,1),k,1,badB);
    auto chosen=improves(k,b.score,a.score)?b:a;
    chosen.recovered=chosen.good()&&(badA||badB);
    return chosen;
}
Entry Request::save(const fs::path& data)const{
    if(!clip||data.empty()||kind<0||kind>=Count||!enough(kind,record.value)||!valid(kind,record.subject))return {};
    const auto dir=folder(data);
    std::error_code ec;
    if(fs::is_symlink(dir,ec))return {};
    fs::create_directories(dir,ec);
    if(ec||fs::is_symlink(dir,ec))return {};
    auto current=best(data,kind);
    if(!improves(kind,record.value,current.score))return current;
    // Alternate copies. Even an interrupted write leaves the best
    // complete result intact, separate from all eight player slots.
    int copy=int(current.copy==0);
    auto dst=location(data,kind,copy),at=index(dst),tmp=at;
    tmp+=".new";
    if(!safe(dst)||!safe(at)||!safe(tmp))return {};
    auto run=clip();
    if(!run||run->size()<2||run->size()>limit||record.at<=run->initial().tick||
        record.at-run->initial().tick>uint64_t(run->size()))return {};
    int mark=int(record.at-run->initial().tick);
    auto card=run->preview(label);
    if(!card.valid()||!run->save(dst,&card))return {};
    std::ostringstream line;
    line<<heading<<" "<<int(kind)<<" "<<std::setprecision(17)<<record.value<<" "<<mark<<" "<<record.subject<<" "<<card.seal;
    std::string info=line.str();
    std::ofstream out(tmp);
    out<<info<<"\n"<<digest(info.data(),info.size())<<"\n";
    out.close();
    if(!out)return {};
    fs::rename(tmp,at,ec);
    if(ec)return {};
    bool broken=false;
    return read(dst,kind,copy,broken);
}
void Book::open(fs::path p){
    *this={};base=std::move(p);
    enabled=!base.empty();
    for(int i=0;i<Count&&enabled;++i)entries[i]=best(base,Kind(i));
    for(int i=0;i<Count;++i)if(entries[i].good()&&(selected<0||
       entries[i].slot.info.date>entries[selected].slot.info.date))selected=i;
}
int Book::filled()const{
    int n=0;for(auto& e:entries)n+=e.good();return n;
}
bool Book::working(Kind k)const{
    const auto& claim=claims[k];
    return claim.pending.value||claim.writing||bool(claim.next);
}
bool Book::busy()const{
    for(int i=0;i<Count;++i)if(working(Kind(i)))return true;
    return false;
}
double Book::progress(Kind k)const{
    const auto& q=claims[k];
    for(double n:{q.pending.value,q.next.record.value,q.writing,entries[k].score})if(n>0.)return n;
    return 0.;
}
void Book::seal(const Game& g,Kind k){
    auto& q=claims[k];
    if(!q.pending.value)return;
    const auto now=g.car.state.tick;
    const auto& run=g.run;
    if(run.size()>=2&&now>=q.pending.at&&now-q.pending.at<4000&&
       run.initial().tick+uint64_t(run.size())==now&&q.pending.at>run.initial().tick){
        q.next={run.clipTail(min(limit-Recording::interval(),goals[k].ticks+int(now-q.pending.at))),g.label(),q.pending,k};
    }
    q.pending={};q.updated=0;
}
void Book::step(const Game& g){
    if(!enabled||base.empty()||g.reviewing||g.mode==Mode::Compare)return;
    auto now=g.car.state.tick;
    if(now==meter.last)return;
    readings=meter.read(g);
    for(int i=0;i<Count;i++){
        auto kind=Kind(i);
        auto& q=claims[i];
        if(q.pending.value&&(now<=q.updated||q.pending.at<=g.run.initial().tick))q.pending={};
        auto h=readings[i];
        if(h.value>attempt[i].value||(kind==Strike&&h.value>0.))attempt[i]=h;
        if(improves(kind,h.value,progress(kind))){
            q.pending=h;q.updated=now;q.error=false;selected=i;
        }
        // Give the object time to land, or the car to settle. There is
        // only one file job per personal best, not one per sample.
        if(q.pending.value&&now-q.updated>=post)seal(g,kind);
    }
}
void Book::finish(const Game& g){
    for(int i=0;i<Count;i++)seal(g,Kind(i));
}
std::optional<Request> Book::take(){
    for(auto& q:claims)if(!q.writing&&q.next){
        auto request=std::move(q.next);
        q.next={};q.writing=request.record.value;
        return request;
    }
    return {};
}
void Book::complete(const Request& request,const Entry& entry){
    auto k=request.kind;auto& slot=claims[k];
    slot.writing=0.;
    slot.error=!entry.good();
    if(entry.good()){
        entries[k]=entry;
    }
}
} // namespace pg::highlights
