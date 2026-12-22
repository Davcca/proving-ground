#pragma once
#include "valley.hpp"
#include <filesystem>
#include <iosfwd>

namespace pg {struct Car;}
namespace pg::alpine {
// Road timings use the same horizontal survey as the painted lines,
// independent of the slope and the driver's chosen lateral line.
constexpr int sectors=6,intervals=sectors*80;
constexpr double timeout=15.*60.;
inline double distance(){return pass().topLine()-lowLine;}
inline double line(int gate,bool down=false){
    return lowLine+distance()*double(down?sectors-gate:gate)/sectors;
}
constexpr const char* section(int i,bool down){
    constexpr const char* name[]={"Forest","Horseshoe","Switchbacks","Saddle","Treeline","Snowfield"};
    return name[down?sectors-1-i:i];
}
constexpr int boards=2*int(Weather::Count);
constexpr int board(Weather sky,bool down){return int(sky)*2+int(down);}
enum class Result {Free,Live,Finish,Wide,Contact,Turned,Lost,OutOfTime};
const char* reason(Result result);

struct Split {
    double seconds=0.,charge=0.,adjusted=0.,hot=0.,kmh=0.;
    bool operator==(const Split&)const=default;
};
struct Card {
    double entryKmh=0.,soc=0.;
    std::array<Split,sectors> gates{};
    const Split& final()const{return gates.back();}
    double elapsed()const{return final().seconds;}
    bool valid()const;
    bool operator==(const Card&)const=default;
};
struct PB {
    // Each time is the interpolated instant of first passage, in ms.
    std::array<uint32_t,intervals+1> trace{};
    Card fast,efficient;
    double longest=0.;
    bool operator==(const PB&)const=default;
    double secondsAt(double metres,bool trail=false)const;
    bool valid(int id)const;
    void read(std::istream&);
    void write(std::ostream&)const;
};
struct Log {
    std::array<PB,boards> best{};
    static constexpr size_t maxBytes=80000;
    bool load(const std::filesystem::path&,bool trail=false);
    bool save(const std::filesystem::path&,bool trail=false)const;
};
struct Trip {
    using Trace=std::array<uint32_t,intervals+1>;
    Result result=Result::Free;
    bool down=false,trail=false;
    Weather sky=Weather::Clear;
    bool fastest=false,efficient=false,farthest=false,persisted=true;
    int cleared=0;
    double metres=0.,furthest=0.,seconds=0.,sinceSplit=0.,after=0.;
    double charge=0.,net=0.,hot=0.,delta=0.,previousBest=0.,previousEnergy=0.,previousDistance=0.;
    Card card{};
    Trace trace{};
    bool running()const{return result==Result::Live;}
    bool finished()const{return result==Result::Finish;}
    bool active()const{return result!=Result::Free;}
    bool resultCard()const{return active()&&!running()&&after<(finished()?12.:6.);}
    bool ice()const{return sky==Weather::Frost;}
    bool update(const Car&,Log&,bool forest=false);
private:
    struct Last {
        bool valid=false;
        double s=0.,d=0.,speed=0.,soc=0.,hot=0.;
        uint32_t strikes=0;
        int episodes=0;
    } last;
    double mass=0.,still=0.;
    int samples=0;
    bool end(Result,PB&);
};
} // namespace pg::alpine
