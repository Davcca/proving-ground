#pragma once
#include "renderer.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace pg::art {
// Command completion is independent of the display and physics threads.
// Only the drawing thread reads the queue. A late frame is never waited
// on and an old measurement cannot affect a new scale or window.
class Resolution {
    static constexpr int buffers=8;
    struct Sample {
        std::shared_ptr<FrameClock> pending;
        int scale=0;
    };
    std::array<Sample,buffers> queue{};
    int first=0,used=0;
    Video last{};
    int width=0,height=0,scale=0;
    int warm=4,valid=0,continuous=0,headroom=0;
    std::array<double,24> elapsed{};
    bool paused=true;
    double completed=0.;

    void clear(){
        for(auto& q:queue)q={};
        first=used=valid=continuous=headroom=0;warm=4;completed=0.;
    }
    void change(int requested){
        scale=std::clamp(requested,last.floorScale(),last.quality.scale);
        valid=continuous=headroom=0;warm=4;
    }
    void observe(double ms){
        if(!std::isfinite(ms)||ms<.01||ms>1000.)return;
        if(warm){--warm;return;}
        const int rate=last.fps(),length=std::clamp(rate/4,8,24);
        const double target=1000./rate;
        elapsed[valid++]=ms;
        continuous=ms>1.31*target?continuous+1:0;
        // A brief camera cut or shader upload should not soften the
        // image. React early only to a sustained, serious overload.
        bool urgent=continuous>=5;
        if(!urgent&&valid<length)return;
        auto begin=elapsed.begin();
        std::sort(begin,begin+valid);
        double median=elapsed[valid/2],upper=elapsed[(valid*4-1)/5],peak=elapsed[valid-1];
        valid=0;
        if(urgent||median>.897*target||upper>target){
            headroom=0;
            // Parts of the cost (geometry, reflections, the HUD) are
            // independent of render area. Err on the side of gradual
            // changes instead of trying to identify them from one frame.
            double estimate=std::max(median,upper*.90);
            int next=5*int(std::floor(.5+scale*.2*std::sqrt(.78*target/estimate)));
            change(std::clamp(next,scale-20,scale-5));
        }else if(scale<last.quality.scale){
            double step=(scale+5.)/scale;
            if(upper*step*step<.831*target&&peak<1.10*target){
                // Returning to full detail takes longer than stepping
                // down, with a different threshold to avoid oscillation.
                headroom+=length;
                if(headroom>=rate*.85){
                    bool fast=upper<.476*target;
                    change(scale+(fast?10:5));
                }
            }else headroom=0;
        }
    }
public:
    bool active()const{return !paused;}
    int percent()const{return scale;}
    std::shared_ptr<FrameClock> prepare(Video& frame,bool moving,int w,int h){
        if(!moving||!frame.adaptive||frame.floorScale()>=frame.quality.scale||w<2||h<2){
            if(!paused){clear();paused=true;}
            return {};
        }
        if(paused||frame!=last||w!=width||h!=height){
            clear();
            if(frame!=last||w!=width||h!=height)scale=frame.quality.scale;
            width=w;height=h;last=frame;paused=false;
        }
        while(used){
            auto& item=queue[first];
            if(!item.pending->ready.load(std::memory_order_acquire))break;
            // Metal can schedule the next frame before the previous
            // one finishes. Count the busy interval only once. The
            // idle gap in a paced drive never contributes to GPU cost.
            const auto& t=*item.pending;
            if(t.valid&&t.end>completed&&t.start>0.&&t.end>t.start&&std::isfinite(t.end)){
                double ms=(t.end-std::max(completed,t.start))*1000.;
                completed=t.end;
                if(item.scale==scale)observe(ms);
            }
            item={};first=(first+1)%buffers;--used;
        }
        frame.quality.scale=scale;
        // A failed command or a skipped draw need not leave an
        // uncompleted clock blocking all future measurements.
        if(used==buffers){queue[first]={};first=(first+1)%buffers;--used;}
        auto& next=queue[(first+used)%buffers];++used;
        next={std::make_shared<FrameClock>(),scale};
        return next.pending;
    }
};
} // namespace pg::art
