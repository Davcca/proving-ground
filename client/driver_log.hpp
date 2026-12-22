#pragma once
#include "game.hpp"
#include <algorithm>
#include <array>
namespace pg::art::logbook {
// Scoreboards remain authoritative. A test-day finish is one result but
// carries five independent stage awards earned during that same run.
constexpr int apronPage=series::pages,loopPage=apronPage+1,worksPage=loopPage+1,
              dayPage=worksPage+1,pages=dayPage+1;
constexpr int count=series::count+apron::count+loop::count+works::count+days::count,
              medals=3*(count+days::count*(days::stages-1));
constexpr int rows(int page){
    return page<apronPage?series::perPage:page==apronPage?apron::count:
        page==loopPage?loop::count:page==worksPage?works::count:days::count;
}
constexpr const char* title(int page){
    return page<apronPage?series::sections[page]:page==apronPage?"The Apron":
        page==loopPage?"High Loop":page==worksPage?"The Works":"Test days";
}
struct Position{
    int page=0,index=0;
    bool operator==(const Position&)const=default;
    Position next()const{
        return index+1<rows(page)?Position{page,index+1}:Position{(page+1)%pages,0};
    }
};
struct Score {
    bool complete=false;
    int medals=0,stages=1,checkpoint=0;
    double best=0;
    int rank()const{return medals/stages;}
    bool gold()const{return medals==3*stages;}
};
inline Score read(const Game& game,Position at){
    auto [p,i]=at;
    if(p<apronPage){
        int id=p*series::perPage+i;
        auto& e=game.journal.entries[id];
        return {e.finishes!=0,e.award(id),1,0,e.value};
    }
    if(p==dayPage){
        auto& e=game.calendar.entries[i];
        return {e.best.done==days::stages,e.best.medals(i),days::stages,
                e.saved()?e.session.done:0,e.best.elapsed()};
    }
    auto single=[&](auto& b){
        auto& e=b.best[i];
        return Score{e.seconds>0.,e.medals(i),1,0,e.value};
    };
    if(p==apronPage)return single(game.arcade);
    if(p==loopPage)return single(game.loops);
    return single(game.machinery);
}
enum class Find{Open,Improve,Saved};
struct Summary {
    struct Total {
        int done=0,gold=0,earned=0,available=0,saved=0;
        void add(Score s){
            done+=s.complete;gold+=s.gold();earned+=s.medals;
            available+=3*s.stages;saved+=s.checkpoint!=0;
        }
    };
    Total all;
    std::array<Total,pages> sections{};
    static constexpr int longest=std::max({series::perPage,apron::count,loop::count,works::count,days::count});
    std::array<std::array<Score,longest>,pages> results{};
    explicit Summary(const Game& game){
        for(int p=0;p<pages;++p)for(int i=0;i<rows(p);++i){
            Score s=read(game,{p,i});
            results[p][i]=s;all.add(s);sections[p].add(s);
        }
    }
    std::optional<Position> find(Position from,Find goal)const{
        auto pos=from;
        for(int i=0;i<count;++i){
            pos=pos.next();
            auto s=results[pos.page][pos.index];
            if(goal==Find::Saved?s.checkpoint!=0:
               goal==Find::Improve?(s.complete&&!s.gold()):!s.complete)return pos;
        }
        return {};
    }
    Position first()const{
        Position before{pages-1,rows(pages-1)-1};
        for(auto goal:{Find::Saved,Find::Open,Find::Improve})
            if(auto pos=find(before,goal))return *pos;
        return {};
    }
    int first(int p)const{
        for(int i=0;i<rows(p);++i)if(results[p][i].checkpoint)return i;
        for(int i=0;i<rows(p);++i)if(!results[p][i].complete)return i;
        for(int i=0;i<rows(p);++i)if(!results[p][i].gold())return i;
        return 0;
    }
};
} // namespace pg::art::logbook
