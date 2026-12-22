#pragma once
#include "blueprint.hpp"
#include "lane_run.hpp"
#include <vector>

namespace pg::slide {
// Individual results use the actual road, tires and driving aids. There
// is no assist or target yaw injected for a practice attempt.
struct Lesson {
    const char* name;
    const char* hint;
    int recipe;
    int kicks;
};
inline constexpr std::array lessons{
    Lesson{"Snow","Make one short correction. Unwind before the car swings back.",19,1},
    Lesson{"Ice","Use less steering on the ice. Look past the second gate.",18,1},
    Lesson{"Wet to snow","Centre the wheel between kicks. Either one can go either way.",17,2}
};
inline constexpr int count=int(lessons.size());
inline constexpr int set=count;
inline constexpr double deadband=.06;
inline constexpr int neutralTicks=100,fastMS=500;
builder::Plan course(int lesson,unsigned directions);

struct Score {
    // Each level includes the previous one. Ties use total recovery time.
    enum Rank { Retry, Held, Clean, Quick };
    int value=Retry;
    double seconds=0.;
    bool valid(int i)const;
    bool better(Score prior)const{
        return value>prior.value||(value==prior.value&&value&&seconds<prior.seconds);
    }
    bool operator==(const Score&)const=default;
};
inline constexpr std::array grades={"Try again","Held","Clean","Quick"};
struct Log {
    std::array<Score,count+1> best{};
    bool save(const std::filesystem::path&)const;
    bool load(const std::filesystem::path&);
    bool award(int i,Score result);
};
struct Series {
    int next=0;
    Score total{};
    void begin(int id);
    bool add(int id,Score result);
};
struct Correction {
    int bay=-1,side=0,first=0;
    double impact=0.,speed=0.,when=0.,recovery=0.,yaw=0.,excursion=0.;
    bool early=false,slow=false;
    int delayMS()const{return int(std::lround(1000.*(when-impact)));}
    bool timely()const{return !early&&!slow&&first==side&&first&&delayMS()>0&&delayMS()<=fastMS;}
    bool operator==(const Correction&)const=default;
};
struct Point {
    double time,steer,yaw;
    bool operator==(const Point&)const=default;
};
// A recorder for the driver only. A complete assessment can be derived
// from an ordinary saved drive with the same tick observer.
struct Run {
    int id=0,started=0,centred=0,ticks=0;
    int gates=0,needed=0;
    bool finished=false,doubled=false;
    builder::Pass::State status=builder::Pass::Approach;
    std::array<Correction,2> moves;
    std::vector<Point> trace;
    Score score{};
    void begin(int index);
    void sample(const Car&,const builder::Pass&);
    void assess();
    bool operator==(const Run&)const=default;
};
} // namespace pg::slide
