#pragma once
#include "coach.hpp"

namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
enum class Screen;
struct GoldView {
    struct Job;
    struct Seek;
    std::shared_ptr<Job> job;
    std::shared_ptr<Seek> seek;
    std::shared_ptr<Game> example,personal;
    std::shared_ptr<const Recording> source,other;
    coach::Notes notes;
    std::vector<double> savedTravel;
    Screen from{};
    int id=-1,position=0,display=0,rate=3,view=0;
    bool playing=false,split=false,failed=false,aligned=false;
    int personalEnd=0,personalSync=-1;
    bool syncAvailable()const;
    bool byDistance()const{return aligned&&!coach::station(id);}
    int offset()const;
    int pairedTick(int t)const;
    bool seeking()const;
    double owed=0;
    static int event(const Pilot&);
    static bool scoredStation(const Pilot&);
    bool waiting()const{return !source&&!failed;}
    double speed()const;
    int end()const;
    void open(Pilot&);
    void close(Pilot&);
    void update(Pilot&);
    void key(Pilot&,Key);
    void pick(Pilot&,double fraction);
    void go(Pilot&,int at);
    void frame(Pilot&,Frame&,double aspect);
    void draw(Pilot&);
    void watch(Pilot&);
};
}
