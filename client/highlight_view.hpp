#pragma once
#include "highlight_book.hpp"

namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
enum class Screen;
struct HighlightView {
    highlights::Book book;
    struct Writer;
    struct Reader;
    std::shared_ptr<Writer> writing;
    std::shared_ptr<Reader> reading;
    std::shared_ptr<Game> scene;
    Screen parent{},origin{};
    int from=0,page=0,focus=-1;
    double previousBest=0.;
    highlights::Kind choice=highlights::Jump;
    bool watchRequested=false,watching=false,staged=false,invalid=false;
    double delay=0.;
    std::string alert;
    double until=0.;
    void open(Pilot&);
    void close(Pilot&);
    void resume(Pilot&);
    void select(Pilot&,int index);
    void key(Pilot&,Key);
    void button(Pilot&,double x,double y,bool brief=false)const;
    void frame(Pilot&,Frame&,double aspect);
    void draw(Pilot&)const;
    void update(Pilot&);
    void finish();
    void abandon();
    void stage(Pilot&);
    void watch(Pilot&);
    void enteredDrive(Pilot&,bool repeat=false);
    void gauge(Pilot&)const;
private:
    void load(Pilot&);
    void receive(Pilot&);
};
}
