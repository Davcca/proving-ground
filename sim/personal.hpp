#pragma once
#include "model.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <filesystem>

// Small local leaderboards. Stage an exact, checksummed read-back before
// replacing either file. Preserve the last good version through recovery.
namespace pg::personal {
namespace fs=std::filesystem;
template<class Book> bool read(Book& book,const fs::path& path,const char* magic){
    std::error_code e;
    size_t maxBytes=4096;
    if constexpr(requires{Book::maxBytes;})maxBytes=Book::maxBytes;
    if(fs::file_size(path,e)>maxBytes||e||fs::is_symlink(path,e)||e)return false;
    std::ifstream in(path,std::ios::binary);
    std::string header;
    if(!std::getline(in,header))return false;
    uint64_t expected;
    std::string tag;
    if(!(std::istringstream(header)>>tag>>std::hex>>expected)||tag!=magic)return false;
    std::string payload{std::istreambuf_iterator<char>(in),{}};
    if(digest(payload.data(),payload.size())!=expected)return false;
    std::istringstream rows(payload);
    Book result;
    for(int i=0;i<int(result.best.size());++i){
        auto& r=result.best[i];
        if constexpr(requires{r.read(rows);})r.read(rows);
        else rows>>r.value>>r.seconds;
        if(!rows||!r.valid(i))return false;
    }
    if(!(rows>>std::ws).eof())return false;
    book=result;return true;
}
template<class Book> bool load(Book& book,const fs::path& dir,const char* filename,const char* magic){
    if(dir.empty())return false;
    auto path=dir/filename;
    return read(book,path,magic)||read(book,path.string()+".bak",magic);
}
template<class Book> bool save(const Book& book,const fs::path& dir,const char* filename,const char* magic){
    const auto& best=book.best;
    if(dir.empty())return false;
    std::error_code e;
    fs::create_directories(dir,e);
    if(e)return false;
    std::ostringstream data;
    data<<std::setprecision(std::numeric_limits<double>::max_digits10);
    for(auto& r:best){
        if constexpr(requires{r.write(data);})r.write(data);
        else data<<r.value<<' '<<r.seconds<<'\n';
    }
    auto payload=data.str();
    auto path=dir/filename;
    auto temp=path.string()+".new";
    if(fs::is_symlink(temp,e)||fs::is_symlink(path,e))return false;
    std::ofstream out(temp,std::ios::binary|std::ios::trunc);
    out<<magic<<" "<<std::hex<<digest(payload.data(),payload.size())<<'\n'<<payload;
    out.close();
    Book check;
    if(!out||!read(check,temp,magic)||check.best!=best)return false;
    if(read(check,path,magic)){
        auto backup=path.string()+".bak";
        if(fs::is_symlink(backup+".new",e))return false;
        fs::copy_file(path,backup+".new",fs::copy_options::overwrite_existing,e);
        if(!e)fs::rename(backup+".new",backup,e);
        if(e)return false;
    }
    fs::rename(temp,path,e);
    return !e;
}
} // namespace pg::personal
