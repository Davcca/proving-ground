#pragma once
#include "game.hpp"
#include <memory>
#include <vector>
namespace pg::art {
class Pilot;
enum class Key;
struct RetryPicker {
    struct Job;
    struct Chart;
    struct Cue {int position;const char* title;};
    std::shared_ptr<Job> job;
    std::shared_ptr<const Chart> chart;
    int series=-1;
    std::shared_ptr<RestartPoint> preview;
    std::vector<Cue> cues;
    int position=0,end=0,zoom=0,center=0,view=0,cursor=0;
    bool paused=false,hidden=false,pending=false,error=false;
    bool active()const{return bool(job);}
    void open(Pilot&);
    void close(Pilot&);
    void key(Pilot&,Key);
    void update(Pilot&);
    void draw(Pilot&);
    void pick(Pilot&,double fraction);
    void jump(Pilot&,int k);
    void setPoint(Pilot&);
    std::pair<int,int> range()const;
};
}
