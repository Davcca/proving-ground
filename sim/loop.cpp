#include "loop.hpp"
#include "personal.hpp"

namespace pg::loop {
namespace {
constexpr const char* filename="high-loop-v1.txt";
constexpr const char* tag="PG-HIGH-LOOP-1";
}
int award(int id,double value){
    auto g=goals[id];
    auto cleared=[&](double target){return smaller(id)?value<=target:value>=target;};
    return cleared(g.bronze)+cleared(g.silver)+cleared(g.gold);
}
int Book::medals()const{
    int sum=0;
    for(int i=0;i<count;i++)sum+=best[i].medals(i);
    return sum;
}
bool Record::valid(int id)const{
    if(!(seconds>=0.&&seconds<=timeLimit&&value>=0.&&value<=350.))return false;
    if(!seconds)return value==0.;
    switch(Event(id)){
        case Event::Four:return value>=1.&&value<=3.&&value==std::floor(value);
        case Event::Float:return value<=seconds;
        case Event::Speed:return value>0.;
        case Event::Stop:return value<5.;
        case Event::Twice:return value==seconds;
        default:return false;
    }
}
bool Book::load(const std::filesystem::path& dir){return personal::load(*this,dir,filename,tag);}
bool Book::save(const std::filesystem::path& dir)const{return personal::save(*this,dir,filename,tag);}
Loads::Loads(const Car& c){
    for(auto& w:c.state.wheels){
        if(w.detached||w.load<1.)continue;
        ++planted;weight+=w.load;
    }
    weight/=(c.sprung.kg+4*spec::wheelMass)*gravity;
}
double Run::seconds()const{return (done()?ended:ticks)*spec::tick;}
double Run::airtime()const{return longest*spec::tick;}
double Run::after()const{return done()?(ticks-ended)*spec::tick:0.;}
bool Run::end(Outcome reason,Book& records){
    ended=ticks;stage=Stage::Done;outcome=reason;
    if(!finished())return false;
    switch(event()){
        case Event::Four:value=scraped?1.:lifted?2.:3.;break;
        case Event::Float:value=airtime();break;
        case Event::Speed:value=topSpeed;break;
        case Event::Stop:value=distance;break;
        case Event::Twice:value=seconds();break;
        default:return false;
    }
    // A finish below bronze is still a personal result. In particular,
    // a clean, fully planted pass on Weightless has a real score of zero.
    Record candidate{value,seconds()};
    if(!candidate.valid(id))return false;
    auto& old=records.best[id];
    if(!old.seconds||(smaller(id)?value<old.value:value>old.value)||
       (value==old.value&&seconds()<old.seconds)){
        old=candidate;newBest=true;return true;
    }
    return false;
}
bool Run::tick(const Car& c,Book& records){
    if(!active())return false;
    const auto& a=c.state;
    V p=a.body.p;
    if(!ticks&&norm2(a.v)<.01&&a.inputs.power<=.04)return false;
    ++ticks;
    if(done())return false;
    if(seconds()>timeLimit)return end(Outcome::Timeout,records);
    highest=max(highest,p.z);
    const auto loads=Loads(c);
    peak=max(peak,loads.weight);
    if(stage==Stage::Park){
        V d=p.flat()-stop();
        distance=norm(d);
        V along=unit(X+Y*arch::pitch);
        if(dot(d,along)>18.)return end(Outcome::Miss,records);
        bool inBox=abs(dot(d,along))<=3.7&&abs(dot(d,left(along)))<=2.36;
        if(!inBox||norm2(a.v)>.15*.15||loads.planted!=4||a.body.r.c.z<.96)parked=0;
        else if(++parked>=175)return end(Outcome::Finish,records);
        return false;
    }

    V mouth=exit();
    if(stage==Stage::Turn){
        turnClear|=p.x-mouth.x>=turnLine&&abs(p.y-mouth.y-turnLine*arch::pitch)<18.&&
                   p.z<1.6&&loads.planted>=2;
        if(!turnClear||a.v.x>-.2||p.x>mouth.x+55.)return false;
        returning=true;stage=Stage::Approach;
        arc=0.;topSpeed=0.;flight=0;
    }

    // Require uninterrupted progress on the inside face of the ribbon.
    // The path coordinate must move through the crown in order. A car on
    // the ground underneath it cannot skip from one mouth to the other.
    double sign=returning?-1.:1.;
    if(stage==Stage::Approach){
        if(sign*(p.x-(returning?mouth.x:arch::start.x))<.32)return false;
        stage=Stage::Climb;
    }
    scraped|=a.shell.contact>1.;
    if(stage==Stage::Climb||stage==Stage::Drop){
        arch::SurfacePoint q;
        if(!arch::query(p,5.,q)||!q.face||q.height<.12||q.height>3.75||
           dot(q.up,a.body.r.c)<.48)return end(Outcome::Fall,records);
        if(abs(q.offset)>arch::half-.58)return end(Outcome::Edge,records);
        double here=returning?arch::length()-q.s:q.s;
        if(here>arc+1.||here+1.5<arc)return end(Outcome::TurnedBack,records);
        arc=max(arc,here);
        offset=q.offset*sign;
        lifted|=loads.planted!=4;
        if(loads.planted==0&&a.body.r.c.z<-.5){
            ++flight;
            longest=max(longest,flight);
        }else flight=0;
        if(stage==Stage::Climb&&arc>=arch::length()*.5){
            if(a.body.r.c.z>-.85)return end(Outcome::Fall,records);
            stage=Stage::Drop;
            if(firstCrown<0)firstCrown=ticks;
            topSpeed=norm(a.v)*3.6;
            topLoad=loads.weight;
        }
        if(arc>=arch::length()-.35)stage=Stage::Runout;
        return false;
    }
    V base=returning?arch::start:mouth;
    if(sign*(p.x-base.x)<9.)return false;
    if(abs(p.y-base.y-(p.x-base.x)*arch::pitch)>arch::half||a.body.r.c.z<.9||
       loads.planted<3||sign*a.v.x<=0.)return end(Outcome::Miss,records);
    if(scraped&&(event()==Event::Float||event()==Event::Speed))
        return end(Outcome::Scrape,records);
    if(event()==Event::Stop){
        stage=Stage::Park;distance=gap(p.flat(),stop());return false;
    }
    if(event()==Event::Twice&&!returning){stage=Stage::Turn;return false;}
    return end(Outcome::Finish,records);
}
} // namespace pg::loop
