#include "gripcheck.hpp"
#include <algorithm>
#include <cmath>

namespace pg::touch {
namespace {
// Fixed storage keeps the input and output callbacks allocation-free.
template<std::size_t N> double median(std::array<double,N>& samples,int n){
    if(n<=0)return 0.;
    auto middle=samples.begin()+n/2;
    std::nth_element(samples.begin(),middle,samples.begin()+n);
    if(n&1)return *middle;
    return .5*(*middle+*std::max_element(samples.begin(),middle));
}
}
void GripCheck::begin(unsigned session,double now,double gain){
    *this={};
    result.phase=GripResult::Phase::Running;
    result.session=session;
    level=strength*clamp(gain,0.,1.);
    due=now+.58; // Let the player settle after releasing the button.
    if(!session||!std::isfinite(level)||level<.04)cancel();
}
void GripCheck::erase(){
    ring={};values={};size=head=0;previous=0;device=0.;sent=-1.;level=0.;
}
void GripCheck::cancel(){
    if(!result.running())return;
    result.interrupt();
    erase();
}
void GripCheck::sample(double host,std::span<const uint8_t> b){
    if(!result.running()||b.size()!=54||b[0]!=0x42||!std::isfinite(host))return;
    auto word=[&](int i){return uint16_t(uint16_t(b[i])|(uint16_t(b[i+1])<<8));};
    uint32_t stamp=uint32_t(word(30))|(uint32_t(word(32))<<16);
    if(size){
        // Ignore duplicate sensor frames. The microsecond counter can
        // wrap during an ordinary run. Reject a clock reset or dropout.
        uint32_t delta=stamp-previous;
        if(!delta)return;
        if(delta>50000||delta<500){cancel();return;}
        device+=double(delta)*1.e-6;
    }
    V v{double(int16_t(word(34))),double(int16_t(word(36))),double(int16_t(word(38)))};
    ring[head]={host,device,v*(1000./16384.)};
    previous=stamp;
    head=(head+1)%history;
    size=min(history,size+1);
}
GripResult::Reading GripCheck::measure(double at)const{
    if(size<50)return {};
    auto point=[&](int j)->const Frame&{return ring[(head-size+history+j)%history];};
    std::array<double,history> offset{},x{},y{},z{},t{},baseline{};
    for(int j=0;j<size;++j)offset[j]=point(j).host-point(j).device;
    double align=median(offset,size)-at;
    // Gravity changes direction in the player's hands. Estimate a linear
    // baseline from the quiet periods on either side of this click.
    int first=0,last=0;
    double left=0.,right=0.;
    for(int j=0;j<size;j++){
        const auto& f=point(j);
        double ms=t[j]=1000.*(f.device+align);
        int k;
        if(ms>=-82.&&ms<16.){k=first++;left+=ms;}
        else if(ms>=132.&&ms<178.){k=history-1-last++;right+=ms;}
        else continue;
        x[k]=f.accel.x;y[k]=f.accel.y;z[k]=f.accel.z;
    }
    // The Puck alternates 4 and 8 ms reports, even with no movement.
    // Test coverage on the sensor clock. A short run at half rate is
    // adequate if the click and both quiet periods were sampled.
    if(first<11||last<5||left/first< -56.||left/first> -11.||
       right/last<143.||right/last>167.)return {};
    left/=first;right/=last;
    V a{median(x,first),median(y,first),median(z,first)};
    auto back=[&](auto& samples){
        std::copy(samples.end()-last,samples.end(),samples.begin());
        return median(samples,last);
    };
    V b{back(x),back(y),back(z)};
    if(norm(b-a)>22.||abs(norm(a)-1000.)>70.)return {};
    auto power=[&](int j){
        V expected=a+(b-a)*((t[j]-left)/(right-left));
        return norm2(point(j).accel-expected);
    };
    int quiet=0;
    double peakQuiet=0.;
    for(int j=0;j<size;j++)if((t[j]>=-82.&&t[j]<16.)||(t[j]>=132.&&t[j]<178.)){
        double p=power(j);
        peakQuiet=max(peakQuiet,p);
        baseline[quiet++]=p;
    }
    double noise=median(baseline,quiet);
    if(noise>36.||peakQuiet>900.)return {};
    double total[2]{},weight[2]{};
    int count[2]{};
    for(int j=1;j+1<size;++j){
        double gap=t[j+1]-t[j];
        if(gap>10.5&&t[j]<120.&&t[j+1]>32.)return {};
        int band=t[j]>=32.&&t[j]<64.?0:t[j]>=69.&&t[j]<120.?1:-1;
        if(band<0)continue;
        double w=min(8.2,.5*(t[j+1]-t[j-1]));
        total[band]+=w*max(0.,power(j)-noise);
        weight[band]+=w;
        ++count[band];
    }
    // A soft or missing click is not evidence that it settled quickly.
    if(count[0]<4||count[1]<6||weight[0]<23.||weight[1]<37.)return {};
    if(total[0]<weight[0]*max(25.,9.*noise))return {};
    return {sqrt(total[0]/weight[0]),sqrt(total[1]/weight[1])};
}
void GripCheck::finish(){
    // Discard both halves of a pair if one had too much hand movement.
    for(int side=0;side<2;side++){
        auto& hand=result.hands[side];
        for(int profile=0;profile<2;profile++){
            std::array<double,GripResult::pairs> early{},late{};
            int n=0;
            for(int j=0;j<GripResult::total;j+=2){
                if(step(j).side!=side||!values[j].initial||!values[j+1].initial)continue;
                auto& v=values[j+(step(j).crisp!=bool(profile))];
                early[n]=v.initial;late[n]=v.tail;n++;
            }
            hand.accepted=n;
            if(hand.usable())hand.profile[profile]={median(early,n),median(late,n)};
        }
    }
    result.phase=GripResult::Phase::Complete;
    erase();
}
bool GripCheck::ready(double now){
    if(!result.running())return false;
    if(sent>=0.&&now-sent>=.193){
        values[result.count-1]=measure(sent);
        sent=-1.;
        if(result.count==GripResult::total){finish();return false;}
    }
    if(now<due||sent>=0.)return false;
    if(size<50||now-ring[(head+history-1)%history].host>.032){cancel();return false;}
    return true;
}
void GripCheck::written(double at){
    if(!result.running()||sent>=0.||result.count>=GripResult::total)return;
    ++result.count;
    sent=at;
    due=at+.273;
}
} // namespace pg::touch
