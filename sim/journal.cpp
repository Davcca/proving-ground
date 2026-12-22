#include "series.hpp"
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
namespace pg::series {
namespace {
namespace fs=std::filesystem;
constexpr const char* filename="driver-records-v1.txt";
bool readFile(Journal& into,const fs::path& path){
    std::error_code e;
    if(fs::file_size(path,e)>65536||e)return false;
    std::ifstream stream(path,std::ios::binary);
    uint64_t expected;
    std::string header;
    if(!std::getline(stream,header))return false;
    std::istringstream meta(header);
    std::string title;
    if(!(meta>>title>>std::hex>>expected)||title!="PG-TESTS-1")return false;
    std::string text{std::istreambuf_iterator<char>(stream),{}};
    if(digest(text.data(),text.size())!=expected)return false;
    std::istringstream input(text);
    Journal result{};
    std::array<bool,count> seen{};
    for(;;){
        std::string key;
        if(!(input>>key))break;
        Record item;
        if(!(input>>item.value>>item.seconds>>item.finishes)||
           !(item.value>=0&&item.value<1.e5&&item.seconds>0&&item.seconds<3600&&
             item.finishes>0&&item.finishes<1000000000))return false;
        for(int i=0;i<count;i++)if(task(i).key==key){
            if(seen[i])return false;
            result.entries[i]=item;seen[i]=true;break;
        }
    }
    into=result;return true;
}
}
bool Journal::load(const std::filesystem::path& dir){
    if(dir.empty())return false;
    auto path=dir/filename;
    return readFile(*this,path)||readFile(*this,path.string()+".bak");
}
bool Journal::save(const std::filesystem::path& dir)const{
    if(dir.empty())return false;
    std::error_code e;
    std::filesystem::create_directories(dir,e);
    if(e)return false;
    std::ostringstream data;
    data<<std::setprecision(std::numeric_limits<double>::max_digits10);
    for(int i=0;i<count;i++){
        auto r=entries[i];
        if(!r.finishes)continue;
        data<<task(i).key<<' '<<r.value<<' '<<r.seconds<<' '<<r.finishes<<'\n';
    }
    auto payload=data.str();
    auto path=dir/filename;
    const auto temp=path.string()+".new";
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    out<<"PG-TESTS-1 "<<std::hex<<digest(payload.data(),payload.size())<<'\n'<<payload;
    out.close();
    if(!out)return false;
    Journal check;
    if(!readFile(check,temp)||check.entries!=entries)return false;
    if(readFile(check,path)){
        auto backup=path.string()+".bak";
        std::filesystem::copy_file(path,backup+".new",std::filesystem::copy_options::overwrite_existing,e);
        if(!e)std::filesystem::rename(backup+".new",backup,e);
        if(e)return false;
    }
    std::filesystem::rename(temp,path,e);
    return !e;
}
int Journal::medals(int page)const{
    int total=0;
    for(int i=0;i<count;++i)if(page<0||i/perPage==page)total+=entries[i].award(i);
    return total;
}
int Journal::complete()const{
    int total=0;
    for(auto& entry:entries)total+=entry.finishes>0;
    return total;
}
bool Journal::submit(int id,double score,double seconds){
    if(id<0||id>=count||!(score>=0.&&score<1.e5&&seconds>0.&&seconds<3600.))return false;
    auto& r=entries[id];
    bool pb=!r.finishes||task(id).better(score,r.value)||(score==r.value&&seconds<r.seconds);
    r.finishes=min(r.finishes+1,999999999u);
    if(pb){r.value=score;r.seconds=seconds;}
    return pb;
}
} // namespace pg::series
