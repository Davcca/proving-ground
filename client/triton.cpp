#include "triton.hpp"
#include <bit>
namespace pg::touch::triton {
namespace {
uint16_t word(Bytes r,int index){return uint16_t(r[index])|(uint16_t(r[index+1])<<8);}
void put(Report& r,int index,int x){
    r.data[index]=uint8_t(x);
    r.data[index+1]=uint8_t(x>>8);
}
}
bool Axes::read(Bytes r){
    if(r.size()<12||(r[0]!=0x42&&r[0]!=0x47))return false;
    int x=int16_t(word(r,10));
    auto trigger=[&](int i){return sat(int16_t(word(r,i))/32767.);};
    stick=-(x/(x<0?32768.:32767.));
    click[0]=(r[5]&0x08)!=0;
    click[1]=(r[4]&0x80)!=0;
    brake=trigger(6);gas=trigger(8);
    return true;
}
void Neutral::observe(double x){
    if(observations>=45)return;
    if(abs(x)>.027){observations=0;return;}
    if(!observations){lo=hi=x;}
    lo=min(lo,x);hi=max(hi,x);
    if(hi-lo>.014){observations=0;return;}
    observations++;
}
double Neutral::center(double x)const{
    double a=observations>=45?min(0.,lo)-.003:-.015;
    double b=observations>=45?max(0.,hi)+.003:.015;
    return x<a?(x-a)/(1.+a):x>b?(x-b)/(1.-b):0.;
}
void History::add(double when,const Axes& axes,double centered){
    if(!std::isfinite(when)||when<=0.)return;
    if(size){
        const auto& prev=points[(next+capacity-1)%capacity];
        if(when<prev.when)return;
        if(when-prev.when>.105)size=0;
    }
    points[next]={when,centered,axes};
    next=(next+1)%capacity;
    size=min(capacity,size+1);
}
const History::Sample* History::at(double age)const{
    if(!(readAt>0.)||!std::isfinite(age))return nullptr;
    double when=readAt-max(0.,age)+1.e-9;
    // Sample-and-hold preserves sharp ends of travel, including reversals.
    // Don't borrow a future command to fill the beginning of a frame.
    for(unsigned i=1;i<=size;++i){
        auto& sample=points[(next+capacity-i)%capacity];
        if(sample.when<=when)return when-sample.when<=.035?&sample:nullptr;
    }
    return nullptr;
}
bool Acknowledgement::read(Bytes r){
    if(r.size()!=6||r[0]!=0x44||r[1]>4||r[1]==2)return false;
    channel=r[1];flags=r[2];return true;
}
bool supports(Bytes descriptor){
    // A Puck exposes four composite HID devices plus a receiver
    // interface. Require the exact *output* report widths before
    // opening a path for actuator traffic. No receiver commands.
    int id=-1,bits=0,count=0;
    bool match[256]{};
    for(size_t i=0;i<descriptor.size();){
        uint8_t head=descriptor[i++];
        if(head==0xfe)return false;
        int n=(head&3)==3?4:(head&3);
        if(i+n>descriptor.size())return false;
        uint32_t v=0;
        for(int k=0;k<n;k++)v|=unsigned(descriptor[i++])<<(8*k);
        switch(head&0xfc){
            case 0x84:id=int(v);break;
            case 0x74:bits=int(v);break;
            case 0x94:count=int(v);break;
            case 0x90:
                if(id>0&&id<256&&bits==8&&!(v&1)){
                    switch(id){
                        case 0x82:case 0x86:match[id]=count==3;break;
                        case 0x83:match[id]=count==9;break;
                        case 0x84:match[id]=count==8;break;
                        case 0x88:match[id]=count==63;break;
                    }
                }
                break;
        }
    }
    return match[0x82]&&match[0x83]&&match[0x84]&&match[0x86]&&match[0x88];
}
uint8_t encode(double x){
    // ITU G.711 mu-law. Sign, three exponent bits, four mantissa bits.
    if(!std::isfinite(x))return 0xff;
    int pcm=int(std::lround(32767.*clamp(x,-1.,1.)));
    int biased=min(32635,abs(pcm))+132;
    int exponent=std::bit_width(unsigned(biased))-8;
    int step=(biased>>(exponent+3))&15;
    return uint8_t(((exponent<<4)|step)^(pcm<0?0x7f:0xff));
}
Report start(){
    static_assert(rate==4000);
    return {{0x86,2,2,9},4};
}
Report stop(unsigned accepted){
    // The mask is populated by the controller's own configure ACKs.
    if(!accepted||accepted>3)return {};
    return {{0x86,1,uint8_t(accepted==3?2:accepted-1),0},4};
}
Report stereo(std::span<const Samples,block> samples){
    Report r{{0x88,block},64};
    for(int i=0;i<block;i++){
        r.data[2+i]=encode(samples[i][2]);
        r.data[33+i]=encode(samples[i][3]);
    }
    return r;
}
Report quiet(int side){
    if(unsigned(side)>1)return {};
    return {{0x83,uint8_t(side),0x80},10};
}
Report note(int side,Pad p,double trim){
    if(unsigned(side)>1||p.shape==Pad::Quiet)return {};
    double amplitude=min(p.level*trim,Accent::shaped(p)?.80:1.);
    if(!std::isfinite(amplitude)||amplitude<.052||!std::isfinite(p.freq)||!std::isfinite(p.end)
       ||!std::isfinite(p.modulation)||!std::isfinite(p.depth))return {};
    int db=clamp(int(std::lround(20.*std::log10(amplitude))),-23,0);
    uint8_t level=uint8_t(db);
    if(p.shape==Pad::Click)return {{0x82,uint8_t(side),uint8_t(amplitude>.74?2:1),level},4};
    auto hz=[](double f){return int(std::lround(clamp(f,45.,360.)));};
    int duration=clamp(p.milliseconds,8,82);
    if(p.shape==Pad::Sweep){
        Report r{{0x84,uint8_t(side),level},9};
        put(r,3,duration);put(r,5,hz(p.freq));put(r,7,hz(p.end));return r;
    }
    Report r{{0x83,uint8_t(side),level},10};
    put(r,3,hz(p.freq));put(r,5,duration);
    put(r,7,int(clamp(p.modulation,0.,125.)));r.data[9]=uint8_t(clamp(p.depth,0.,100.));
    return r;
}
bool Report::valid()const{
    const auto& d=data;
    switch(d[0]){
        case 0x82:return length==4&&d[1]<2&&(d[2]==1||d[2]==2)&&int8_t(d[3])<=0;
        case 0x83:return length==10&&d[1]<2&&int8_t(d[2])<=0&&word(d,5)<=82&&word(d,3)<=360;
        case 0x84:return length==9&&d[1]<2&&int8_t(d[2])<=0&&word(d,3)<=82&&word(d,5)<=360&&word(d,7)<=360;
        case 0x86:return length==4&&((d[1]==1&&d[2]<=2&&!d[3])||(d[1]==2&&d[2]==2&&d[3]==9));
        case 0x88:return length==64&&d[1]==block;
        default:return false;
    }
}
void SignalTrace::Hand::merge(const Hand& newer){
    low=min(low,newer.low);
    high=max(high,newer.high);
    if(newer.pedal!=Cue::None)pedal=newer.pedal;
    pad|=newer.pad;
}
void SignalTrace::Packet::read(double time,const Report& wire,const Synth& synth,bool profile){
    *this={};
    if(wire.length!=64||wire.data[0]!=0x88||wire.data[1]!=block)return;
    at=time;crisp=profile;
    for(int i=0;i<2;++i){
        auto& h=side[i];
        h.pedal=synth.stroke(i).kind;
        for(int j=0;j<block;++j){
            // Decode the final mu-law bytes, after peak limiting.
            unsigned x=uint8_t(~wire.data[2+i*block+j]);
            int sample=((((x&15)<<3)+132)<<((x>>4)&7))-132;
            float value=(x&128?-sample:sample)/32768.f;
            h.high=std::max(h.high,value);
            h.low=std::min(h.low,value);
        }
    }
}
void SignalTrace::add(Packet p){
    if(size&&p.at<ring[(next+ring.size()-1)%ring.size()].at)clear();
    ring[next]=p;next=(next+1)%ring.size();
    if(size<ring.size())++size;
    now=p.at;
}
SignalTrace::Plot SignalTrace::plot()const{
    Plot out{};
    for(unsigned i=0;i<size;++i){
        const auto& p=ring[(next+ring.size()-size+i)%ring.size()];
        double age=now-p.at;
        if(age<0.||age>=window)continue;
        auto& column=out[std::max(0,bins-1-int(age*(bins/window)))];
        column.at=p.at;column.crisp=p.crisp;
        for(int j=0;j<2;++j)column.side[j].merge(p.side[j]);
    }
    return out;
}
} // namespace pg::touch::triton
