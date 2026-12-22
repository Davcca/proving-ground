#pragma once
#include "highlights.hpp"
namespace pg::highlights {
struct Entry {
    int copy=-1,subject=-1,cue=0;
    double score=0.;
    library::Slot slot{};
    bool good()const{return copy>=0&&slot.good();}
    bool recovered=false;
};
using Entries=std::array<Entry,Count>;
fs::path location(const fs::path& data,Kind k,int copy);
Entry best(const fs::path& data,Kind k);
struct Request {
    Recording::Pending clip;
    library::Label label{};
    Event record{};
    Kind kind{};
    Entry save(const fs::path& data)const;
    explicit operator bool()const{return bool(clip);}
};
struct Book {
    Entries entries{};
    struct Claim {
        Event pending{};
        uint64_t updated=0;
        double writing=0.;
        bool error=false;
        Request next{};
    };
    std::array<Claim,Count> claims{};
    fs::path base;
    Meter meter;
    Events readings{},attempt{};
    bool enabled=false;
    int selected=-1;
    void open(fs::path);
    void step(const Game&);
    void finish(const Game&);
    double progress(Kind k)const;
    int filled()const;
    bool working(Kind k)const;
    bool busy()const;
    std::optional<Request> take();
    void complete(const Request&,const Entry&);
private:
    void seal(const Game&,Kind);
};
} // namespace pg::highlights
