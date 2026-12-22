#include "blueprint.hpp"
#include <fstream>
namespace pg::builder {
Plan preset(int n){
    n=clamp(n,0,choices-1);
    auto& r=recipes[n];
    auto k=n==0||n==2||n==3||n==7||(n>=9&&n<=11)||n==13||n==15||(n>=23&&n<=26)||n==29?Kit::Raised:Kit::Personal;
    return {r.track,r.speed,0,k,Weather::Clear};
}
bool Plan::valid()const{
    return track.enabled&&track.valid()&&cm==approachLine::normalize(Location::Custom,cm)&&
           kmh>=0&&kmh<=200&&kit<Kit::Count&&sky<Weather::Count;
}
std::optional<Suspension> Plan::suspension()const{
    switch(kit){
    case Kit::Road:return Suspension{};
    case Kit::Circuit:return Suspension{Package::Circuit};
    case Kit::Raised:return Suspension{Package::Raised};
    case Kit::High:return Suspension{Package::Raised,20};
    default:return {};
    }
}
int Plan::match()const{
    for(int i=0;i<choices;i++)if(track==recipes[i].track)return i;
    return -1;
}
namespace {
namespace fs=std::filesystem;
constexpr std::string_view digit="0123456789ABCDEFGHJKMNPQRSTVWXYZ";
constexpr size_t dataChars=4+count*4;
constexpr size_t chars=dataChars+4;
constexpr int weathers=int(Weather::Count);
// PG2 uses mixed radix so an extra object field fits inside the
// existing four characters per section. The radices are wire constants.
constexpr unsigned surfaces=13,profiles=16,steps=21,options=16;
static_assert(int(Surface::Count)==surfaces&&levels==10&&shapes<=profiles&&int(Props::Count)==options);
static_assert(surfaces*surfaces*profiles*steps*options<=1u<<20);
constexpr unsigned mask=(1u<<20)-1;
static_assert(shapes<=16&&levels<32&&int(Surface::Count)<=32&&int(Kit::Count)*weathers<=64);
unsigned check(std::string_view data){
    // Twenty check bits cover all data groups. Never trust a checksum
    // alone. The field limits and the resulting geometry are verified too.
    unsigned c=mask;
    for(unsigned char b:data){
        c^=unsigned(b)<<12;
        for(int i=0;i<8;i++)c=((c<<1) ^ ((c>>19)?0xc1acfu:0u))&mask;
    }
    return c;
}
void group(std::string& out,unsigned n){
    for(int i=15;i>=0;i-=5)out+=digit[(n>>i)&31];
}
constexpr auto title="PG-LANES-1";
constexpr auto filename="lanes-v1.txt";
bool read(Recent& slots,const fs::path& file){
    std::error_code e;
    if(fs::is_symlink(file,e)||!fs::is_regular_file(file,e)||fs::file_size(file,e)>512||e)return false;
    std::ifstream in(file);
    std::string line;
    if(!std::getline(in,line)||line!=title)return false;
    Recent fresh;
    while(std::getline(in,line)){
        auto item=Plan::parse(line);
        if(!item||fresh.n>=Recent::limit||fresh.index(*item)!=-1)return false;
        fresh.plans[fresh.n++]=*item;
    }
    if(!in.eof()||in.bad()||!fresh.n)return false;
    slots=fresh;
    return true;
}
bool write(const Recent& slots,const fs::path& file){
    std::error_code e;
    auto tmp=file;tmp+=".new";
    if(fs::is_symlink(tmp,e)||fs::is_symlink(file,e))return false;
    if(fs::exists(tmp,e)&&(!fs::is_regular_file(tmp,e)||!fs::remove(tmp,e)))return false;
    std::ofstream out(tmp);
    out<<title<<'\n';
    for(int i=0;i<slots.n;i++)out<<slots.plans[i].code()<<'\n';
    out.close();
    Recent verify;
    if(!out||!read(verify,tmp)||verify.n!=slots.n||!std::equal(slots.plans.begin(),slots.plans.begin()+slots.n,verify.plans.begin()))return false;
    fs::rename(tmp,file,e);
    return !e;
}
}
std::string Plan::code()const{
    if(!valid())return {};
    std::string data;
    const bool wind=track.windy(),layers=wind||track.layered();
    std::string out=wind?"PG4":layers?"PG3":track.objects?"PG2":"PG1";
    group(data,unsigned(kmh+256*((cm+100)/5+64*(int(kit)*weathers+int(sky)))));
    for(int i=0;i<count;i++){
        auto b=track.bays[i];
        if(track.objects||layers){
            unsigned pair=b.left+surfaces*(b.right+surfaces*unsigned(track.props(i)));
            group(data,unsigned(b.level+10)+steps*(unsigned(b.shape)+profiles*pair));
            continue;
        }
        data+=digit[int(b.shape)+(b.level<0?16:0)];
        data+=digit[abs(int(b.level))];
        data+=digit[b.left];data+=digit[b.right];
    }
    // A fifth character per bay stores the cover. Group them at
    // the end so the section words still use exactly the PG2 layout.
    if(layers)for(auto& b:track.bays)data+=digit[b.cover];
    if(wind)for(auto& b:track.bays)data+=digit[b.jet];
    group(data,check(out=="PG1"?data:out+data));
    for(size_t i=0;i<data.size();i+=4)out+="-"+data.substr(i,4);
    return out;
}
std::optional<Plan> Plan::parse(std::string_view text){
    if(text.size()>96)return {};
    std::string data;
    for(char c:text){
        if(c=='-'||c==' '||c=='\n'||c=='\r'||c=='\t')continue;
        if(c>='a'&&c<='z')c+='A'-'a';
        if(digit.find(c)==digit.npos)return {};
        data+=c;
    }
    auto version=data.substr(0,3);
    bool wind=version=="PG4",layers=wind||version=="PG3",props=layers||version=="PG2";
    size_t extra=wind?2*count:layers?count:0;
    if(data.size()!=chars+extra+3||(!props&&version!="PG1"))return {};
    data.erase(0,3);
    auto val=[&](size_t i){return unsigned(digit.find(data[i]));};
    auto word=[&](size_t i){return (val(i)<<15)|(val(i+1)<<10)|(val(i+2)<<5)|val(i+3);};
    auto payload=data.substr(0,dataChars+extra);
    if(word(dataChars+extra)!=check(props?version+payload:payload))return {};
    auto header=word(0);
    Plan p;
    p.kmh=header&255;
    p.cm=int((header>>8)&63)*5-100;
    p.kit=Kit((header>>14)/weathers);p.sky=Weather((header>>14)%weathers);
    p.track.enabled=1;
    for(size_t i=0;i<count;i++){
        size_t k=4+4*i;
        if(props){
            unsigned n=word(k);
            int level=int(n%steps)-10;n/=steps;
            auto shape=Shape(n%profiles);n/=profiles;
            auto left=uint8_t(n%surfaces);n/=surfaces;
            auto right=uint8_t(n%surfaces);n/=surfaces;
            if(n>=options)return {};
            p.track.bays[i]={shape,int8_t(level),left,right};
            if(layers){
                unsigned cap=val(dataChars+i);
                if(cap>15)return {};
                p.track.bays[i].cover=cap;
                if(wind){
                    unsigned jet=val(dataChars+count+i);
                    if(jet>2*Bay::winds)return {};
                    p.track.bays[i].jet=jet;
                }
            }
            p.track.setProps(int(i),Props(n));
            continue;
        }
        int n=int(val(k)),level=int(val(k+1));
        if(((n&16)&&!level)||val(k+2)>=surfaces||val(k+3)>=surfaces)return {};
        p.track.bays[i]={Shape(n&15),int8_t(n&16?-level:level),uint8_t(val(k+2)),uint8_t(val(k+3))};
    }
    if(!p.valid()||p.track.windy()!=wind||(!wind&&p.track.layered()!=layers)||(!layers&&bool(p.track.objects)!=props))return {};
    return p;
}
int Recent::index(const Plan& p)const{
    for(int i=0;i<n;i++)if(plans[i]==p)return i;
    return -1;
}
bool Recent::insert(const Plan& p){
    if(!p.valid())return false;
    int i=index(p);
    if(i==0)return false;
    if(i<0){n=min(n+1,limit);i=n-1;}
    while(i>0){plans[i]=plans[i-1];--i;}
    plans[0]=p;return true;
}
void Recent::open(const fs::path& dir){
    *this={};
    if(dir.empty())return;
    if(!read(*this,dir/filename)){
        auto prev=dir/filename;prev+=".bak";
        if(read(*this,prev))loadedBackup=true;
    }
}
bool Recent::save(const fs::path& dir)const{
    if(dir.empty()||n<1||n>limit)return false;
    std::error_code ec;
    fs::create_directories(dir,ec);
    if(ec)return false;
    auto file=dir/filename,prev=file;prev+=".bak";
    Recent prior;
    if(read(prior,file)&&!write(prior,prev))return false;
    return write(*this,file);
}
} // namespace pg::builder
