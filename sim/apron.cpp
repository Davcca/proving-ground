#include "apron.hpp"
#include "model.hpp"
#include "personal.hpp"
#include <stdexcept>
namespace pg::apron {
V pin(int i){
    constexpr auto a=tests[int(Event::Chain)].at;
    // The line starts straight, then bends away from the car.
    V p=a;
    for(int k=0;k<i;k++)p+=heading(clamp((k-2.)*.080,0.,1.16))*.45;
    return p;
}
void arrange(std::vector<LooseMarker>& props){
    auto first=props.size();
    auto add=[&](MarkerType t,V p,Paint paint,double s=1.){
        props.push_back({t,p,0.,s,paint});
    };
    auto rack=[&](V at,MarkerType kind=MarkerType::Barrel){
        for(int i=0;i<4;i++)for(int j=0;j<=i;j++)
            add(kind,at+drum(i,2*j-i),i?White:Amber);
    };
    for(int i=0;i<count;i++){
        auto& t=tests[i];
        if(props.size()!=first+t.first)throw std::logic_error("Misaligned apron marker IDs");
        switch(Event(i)){
        case Event::Sweep:rack(t.at);break;
        case Event::Chain:
            for(int k=0;k<t.size;k++){
                add(MarkerType::Pin,pin(k),k%5==0?Amber:White);
                props.back().yaw=clamp((k-2.)*.080,0.,1.16);
            }
            break;
        case Event::Kick:
            add(MarkerType::Ball,t.at,Amber);
            for(double s:{-1.,1.})add(MarkerType::Pin,t.end+s*(kickHalf+.3)*Y,Blue,1.34);
            break;
        case Event::Curl:add(MarkerType::Ball,t.at,Amber);break;
        case Event::Colors:
            for(int k=0;k<int(std::size(sequence));k++)for(int s:{1,-1})
                add(MarkerType::Barrel,t.at+V{k*16.8,sequence[k]*s*1.44},s>0?Amber:Blue);
            break;
        case Event::Bowl:add(MarkerType::Ball,t.at,Blue);rack(t.end,MarkerType::Pin);break;
        case Event::Count:break;
        }
    }
    if(props.size()!=first+total)throw std::logic_error("Unexpected number of apron props");
}
Marker approach(Location loc,int angle){
    Marker m=start(loc);
    if(contains(loc)&&ballEvent(index(loc))&&angle){
        // Pivot the run-up around the sphere. The start and heading move
        // together. No steering or assistance is added during the shot.
        auto target=tests[index(loc)].at;
        m.yaw=clamp(angle,-angleMax,angleMax)*.25*deg;
        m.p=target+rz(m.yaw)*(m.p-target);
    }
    return m;
}
int award(int i,double value){
    auto g=goals[i];
    auto cleared=[&](double target){return distance(i)?value<=target:value>=target;};
    return cleared(g.bronze)+cleared(g.silver)+cleared(g.gold);
}
int Book::medals()const{
    int sum=0;
    for(int i=0;i<count;i++)sum+=best[i].medals(i);
    return sum;
}
bool Record::valid(int i)const{
    if(!(seconds>=0.&&seconds<=goals[i].seconds+.01&&value>=0.&&value<1.e4))return false;
    if(!seconds&&value)return false;
    return distance(i)||(value<=goals[i].gold&&value==std::floor(value));
}
constexpr const char* filename="apron-v1.txt";
constexpr const char* tag="PG-APRON-1";
bool Book::load(const std::filesystem::path& dir){return personal::load(*this,dir,filename,tag);}
bool Book::save(const std::filesystem::path& dir)const{return personal::save(*this,dir,filename,tag);}
double Round::age()const{return first<0?0.:(ticks-first)*spec::tick;}
double Round::after()const{return done()?(ticks-ended)*spec::tick:0.;}
int Round::tipped()const{return std::popcount(tips);}
int Round::amber()const{return std::popcount(hits&0x1555u);}
int Round::blue()const{return std::popcount(hits&0x2aaau);}
bool Round::tick(const Car& c,Book& book){
    if(!active())return false;
    ++ticks;
    auto& t=tests[id];
    auto& layout=site();
    auto& bodies=c.state.markers;
    int base=int(layout.apronFirst)+t.first;
    auto frame=c.frame();
    // The limit runs across the lane, measured at the foremost body corner
    // even when a player turns sideways or reverses up to the target.
    nose=frame.p.x+max(frame.r.a.x*spec::nose,frame.r.a.x*spec::tail)
          +abs(frame.r.b.x)*(.5*spec::width);
    auto previous=object;
    if(ballEvent(id)){
        auto& m=layout.markers[base];
        auto p=bodies.pose(m,base);
        object=p.p+p.r.c*m.balance();
        speed=bodies.bodies[base].velocity.value();
    }
    if(done())return false;
    auto conclude=[&](Status reason,double result=0.){
        status=reason;ended=ticks;
        seconds=max(spec::tick,age());
        if(!finished())return false;
        value=result;
        auto& best=book.best[id];
        bool better=distance(id)?value<best.value:value>best.value;
        if(!best.seconds||better||(value==best.value&&seconds<best.seconds)){
            best={value,seconds};newBest=true;
        }
        return newBest;
    };
    if(t.line&&nose>t.line)return conclude(Status::Line);
    if(abs(frame.p.y-t.at.y)>16.||frame.p.x<start(location(id)).p.x-15.)
        return conclude(Status::Left);
    for(int k=0;k<t.size;k++){
        int j=base+k;
        if(!bodies.displaced(j))continue;
        hits|=1u<<k;
        auto& m=layout.markers[j];
        // Count each drum or pin just once as it goes past 61 degrees,
        // even if it then bounces back upright.
        if(m.drum()&&!(tips&(1u<<k))&&bodies.pose(m,j).r.c.z<.48){
            tips|=1u<<k;lastTip=ticks;
        }
    }
    bool colors=event()==Event::Colors;
    if(first<0){
        // The near tangent of the lead drums is the timing line.
        // An off-center clip can already have moved a drum before the
        // bumper reaches the plane through the center of the pair.
        if(hits||(colors&&nose>=t.at.x-layout.markers[base].radius())){
            first=ticks;status=Status::Playing;impact=colors?abs(c.speed()):bodies.speed;
        }else if(nose>t.at.x+3.)return conclude(Status::Miss);
        else return false;
    }
    auto goal=goals[id];
    bool timeout=age()>=goal.seconds;
    if(colors){
        value=max(0,amber()-blue());
        if(nose>=t.end.x)return conclude(Status::Finished,value);
        if(timeout)return conclude(Status::Timeout);
    }else if(event()==Event::Kick){
        if(hits&6u)return conclude(Status::Post);
        if(previous.x<t.end.x&&object.x>=t.end.x){
            double f=sat((t.end.x-previous.x)/(object.x-previous.x));
            value=abs(mix(previous.y,object.y,f)-t.end.y);
            return value>goal.bronze?conclude(Status::Wide):conclude(Status::Finished,value);
        }
        if(!bodies.live(base)||timeout)return conclude(Status::Short);
    }else if(event()==Event::Curl){
        value=norm((object-t.end).flat());
        if(!bodies.live(base))return conclude(Status::Finished,value);
        if(timeout)return conclude(Status::Timeout);
    }else{
        value=tipped();
        // Keep checking the stop line after the last pin falls. Running
        // through a rack at speed must never beat stopping on the apron.
        bool stopped=!t.line||norm2(c.state.v)<.04;
        bool all=value==goal.gold&&(ticks-lastTip)*spec::tick>=.45;
        if(timeout||(all&&stopped))return conclude(Status::Finished,value);
    }
    return false;
}
} // namespace pg::apron
