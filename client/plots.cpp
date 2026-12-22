#include "plots.hpp"
#include <limits>
namespace pg::art {
namespace {
double nice(double value){
    auto power=std::pow(10.,std::floor(std::log10(max(value,1.e-6))));
    for(double n:{1.,1.5,2.,2.5,3.,4.,5.,6.,8.,10.})if(n*power>=value)return power*n;
    return power*10.;
}
}
void TracePlot::prepare(const Recording& run,int head,bool dragging){
    int length=run.size(),width=zoom?min(length,span()):length;
    if(!dirty&&to-from==width&&((head>=from&&head<=to)||dragging))return;
    if(dirty||width!=to-from||head<from||head>to){
        from=clamp(head-width/2,0,length-width);to=from+width;
    }
    scan(run,from,to);
}
void TracePlot::scan(const Recording& run,int first,int last){
    from=clamp(first,0,run.size());to=clamp(last,from,run.size());
    int count=to-from+1;
    int bins=min(count,872);
    double low=0.,high=0.;
    peak=from;peakValue=minimum()?std::numeric_limits<double>::infinity():0.;channel=max(0,solo);
    auto append=[&](int lane,int tick,double value){
        auto& l=lines[lane];
        if(!l.empty()&&l.back().x>=tick)return;
        // A flat trace only needs its ends. Keep the first tick of
        // every plateau for the "go to peak" cursor.
        if(l.size()>=2&&l[l.size()-2].y==value&&l.back().y==value)l.back().x=tick;
        else l.push_back({double(tick),value});
    };
    for(int lane=0;lane<4;lane++){
        lines[lane].clear();lines[lane].reserve(2*bins+2);
        if(displayed(lane))append(lane,from,run.channels(from,group)[lane]);
    }
    for(int b=0;b<bins;b++){
        int begin=from+b*count/bins,limit=from+(b+1)*count/bins;
        auto minv=run.channels(begin,group),maxv=minv;
        std::array<int,4> least,most;
        least.fill(begin);most.fill(begin);
        for(int tick=begin+1;tick<limit;tick++){
            auto sample=run.channels(tick,group);
            for(int i=0;i<4;i++)if(displayed(i)){
                if(sample[i]<minv[i]){minv[i]=sample[i];least[i]=tick;}
                if(sample[i]>maxv[i]){maxv[i]=sample[i];most[i]=tick;}
            }
        }
        for(int i=0;i<4;i++)if(displayed(i)){
            low=min(low,double(minv[i]));high=max(high,double(maxv[i]));
            auto value=[&](int tick,double v){
                append(i,tick,v);
                if(moreExtreme(v,peakValue)||(abs(v)==abs(peakValue)&&tick<peak)){
                    peakValue=v;peak=tick;channel=i;
                }
            };
            if(least[i]<most[i]){
                value(least[i],minv[i]);value(most[i],maxv[i]);
            }else{
                value(most[i],maxv[i]);value(least[i],minv[i]);
            }
        }
    }
    for(int i=0;i<4;i++)if(displayed(i))append(i,to,run.channels(to,group)[i]);
    double minimum=telemetry::scales[group].minimum;
    double bound=nice(max({minimum,abs(low),abs(high)}));
    lo=low<0.?-bound:0.;hi=high>0.||lo==0.?bound:0.;
    // Reserve room for a small opposite-sign tail without putting the
    // main signal in only half of the vertical space.
    if(lo<0&&hi>0){
        if(-low<=bound*.25)lo=-bound*.25;
        else if(high<=bound*.25)hi=bound*.25;
    }
    dirty=false;
}
} // namespace pg::art

