#include "works.hpp"
#include "personal.hpp"

namespace pg::works {
namespace {
constexpr const char* filename="works-v1.txt";
constexpr const char* tag="PG-WORKS-1";
}
int award(int id,double score){
    const auto& g=goals[id];
    auto cleared=[&](double target){return smaller(id)?score<=target:score>=target;};
    return cleared(g.bronze)+cleared(g.silver)+cleared(g.gold);
}
int Book::medals()const{
    int sum=0;
    for(int i=0;i<count;i++)sum+=best[i].medals(i);
    return sum;
}
bool Record::valid(int id)const{
    if(!(seconds>=0.&&seconds<=timeLimit&&value>=0.))return false;
    if(!seconds)return value==0.;
    switch(Event(id)){
        case Event::Center:return value<=7.8001;
        case Event::Twin:return value<=90.;
        case Event::Steps:return value>0.&&value<=1000.;
        case Event::Keys:return value==seconds;
        case Event::Flight:return value>0.&&value<=50.;
        default:return false;
    }
}
bool Book::load(const std::filesystem::path& dir){return personal::load(*this,dir,filename,tag);}
bool Book::save(const std::filesystem::path& dir)const{return personal::save(*this,dir,filename,tag);}
double Run::seconds()const{return (done()?ended:ticks)*spec::tick;}
double Run::after()const{return done()?(ticks-ended)*spec::tick:0.;}
int Run::crossed()const{return std::popcount(tipped);}
bool Run::end(Outcome reason,Book& records){
    ended=ticks;outcome=reason;
    if(!finished())return false;
    switch(event()){
        case Event::Center:value=error;break;
        case Event::Twin:value=roll;break;
        case Event::Steps:value=peak;break;
        case Event::Keys:value=seconds();break;
        case Event::Flight:value=air;break;
        default:return false;
    }
    auto& old=records.best[id];
    Record fresh{value,seconds()};
    if(!fresh.valid(id)){outcome=Outcome::Miss;return false;}
    if(!old.seconds||(smaller(id)?value<old.value:value>old.value)||
       (value==old.value&&seconds()<old.seconds)){
        old=fresh;newBest=true;return true;
    }
    return false;
}
bool Run::tick(const Car& c,Book& book){
    if(!active())return false;
    const auto& a=c.state;
    auto& bank=a.bridges;
    if(!ticks&&norm2(a.v)<.01&&a.inputs.power<=.04)return false;
    ++ticks;
    if(done())return false;
    if(seconds()>timeLimit)return end(Outcome::Timeout,book);
    V p=a.body.p;
    double side=abs(p.x-tilt::track[id]);
    if(side>3.1||p.y<start(location(id)).p.y-6.)return end(Outcome::Edge,book);
    if(a.body.r.c.z<.48||a.ev.cut>.5)return end(Outcome::Broken,book);
    int planted=0;
    for(auto& wheel:a.wheels){
        if(wheel.detached)return end(Outcome::Broken,book);
        if(wheel.load>=80.)++planted;
        peak=max(peak,wheel.load*.001);
    }
    roll=max(roll,abs(std::atan2(a.body.r.b.z,a.body.r.c.z))/deg);
    int lo=tilt::first[id],hi=tilt::first[id+1];
    if(boarded<0&&bank.at[lo].load>1.)boarded=ticks;
    for(int i=lo;i<hi;i++){
        const auto& d=tilt::decks[i];
        if(bank.at[i].q< -d.limit&&abs(p.y-d.pin.y)<d.half.y+4.)tipped|=1u<<(i-lo);
    }
    distance=finish(id)-p.y;
    if(event()==Event::Center){
        // A static car balances when its weight about the pin cancels
        // the return spring. The loaded center includes all four wheels.
        const auto& d=tilt::decks[lo];
        auto m=c.metrics();
        offset=balanceLine(m.mass)-m.center.y;
        if(abs(p.y-d.pin.y)<1.9&&side<1.10&&planted==4&&bank.at[lo].load>.65*m.mass*gravity&&
           norm2(a.v)<sq(.16)&&abs(bank.at[lo].w)<.012&&abs(bank.angle(lo))<7.7*deg){
            double angle=abs(bank.angle(lo))/deg;
            error=held?max(error,angle):angle;
            if(++held>=holdTicks)return end(Outcome::Finish,book);
        }else held=0;
        if(p.y>d.pin.y+d.half.y+1.)return end(Outcome::Miss,book);
        return false;
    }
    if(event()==Event::Flight){
        if(peak>landingLimit)return end(Outcome::Overload,book);
        if(!landed&&p.y>tilt::decks[lo].pin.y){
            if(!planted){
                if(!airStart)airStart=p.y;
                air=max(0.,p.y-airStart);
            }else if(airStart){
                // First touchdown must load the receiving bridge. Short
                // hops on the entry deck do not count as a jump.
                if(bank.at[hi-1].load>60.&&air>1.){
                    landed=true;tipped|=2;
                }else{airStart=air=0.;}
            }
        }
        if(!landed&&p.y>tilt::decks[hi-1].pin.y+tilt::decks[hi-1].half.y)
            return end(Outcome::Miss,book);
    }else{
        double width=event()==Event::Twin?.54:event()==Event::Steps?.99:.67;
        if(p.y>tilt::decks[lo].pin.y-tilt::decks[lo].half.y-1.&&side>width)return end(Outcome::Edge,book);
    }
    if(distance>0.)return false;
    if(event()==Event::Flight){
        if(!landed||!(bank.touched&(1u<<lo))||planted<2)return end(Outcome::Miss,book);
    }else if(crossed()!=number(id))return end(Outcome::Miss,book);
    return end(Outcome::Finish,book);
}
}
