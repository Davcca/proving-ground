#pragma once
#include "game.hpp"
#include <algorithm>
#include <span>

namespace pg::gold {
enum class Pedal { Power,Coast,Brake,Park };
struct Contact {
    V at{};
    double metres=0.,speed=0.,power=0.,brake=0.,park=0.;
    int tick=0,gear=1;
    Pedal foot()const{
        return park>.13?Pedal::Park:brake>.045?Pedal::Brake:power>.035?Pedal::Power:Pedal::Coast;
    }
};
struct Mark {
    V center{},forward{};
    double distance=0.;
    Pedal foot=Pedal::Coast;
    bool reverse=false;
};
struct Fix {
    Contact here{};
    double gap=0.,toChange=-1.;
    Pedal next=Pedal::Coast;
    bool shift=false,valid=false;
};
// A driver's notebook, kept separately from both simulation states.
// Each bend keeps its own gate interval, even on a multi-lap challenge.
class Line {
    static constexpr int stride=10;
    std::vector<Contact> knots;
    std::vector<int> gates;
    std::vector<double> levels;
    std::vector<Mark> paint;
    std::vector<size_t> change;
    int event=-1;
    double length=0.;
    double distance(size_t i)const{return knots[i].metres;}
    size_t locate(double metres)const{
        auto i=std::lower_bound(knots.begin(),knots.end(),metres,[](const Contact& a,double s){return a.metres<s;});
        return std::min(knots.size()-1,size_t(i-knots.begin()));
    }
    static Contact blend(const Contact& a,const Contact& b,double t){
        auto q=t>=.5?b:a;
        q.at=mix(a.at,b.at,t);q.metres=mix(a.metres,b.metres,t);
        q.speed=mix(a.speed,b.speed,t);q.tick=int(std::lround(mix(double(a.tick),double(b.tick),t)));
        q.power=mix(a.power,b.power,t);q.brake=mix(a.brake,b.brake,t);q.park=mix(a.park,b.park,t);
        return q;
    }
    Contact at(double metres)const{
        size_t i=locate(metres);
        if(!i)return knots[0];
        double d=distance(i)-distance(i-1);
        return blend(knots[i-1],knots[i],d>1.e-6?sat((metres-distance(i-1))/d):0.);
    }
public:
    bool ready()const{return event>=0&&!knots.empty();}
    int id()const{return event;}
    double extent()const{return length;}
    size_t count()const{return paint.size();}
    // The verified example drive is immutable. It supplies the actual
    // post-shaping pedal commands sampled at 500 Hz and a thin pose strip.
    // Grouping over 100 ms prevents single-tick pulses from flashing.
    bool build(int id,const Recording& run,std::span<const double> travel,std::span<const int> crossed){
        *this={};
        const int steps=run.size();
        if(id<0||id>=series::count||steps<2||run.offset()||travel.size()!=size_t(steps+1)||
           !std::is_sorted(travel.begin(),travel.end())||travel.front()!=0.||travel.back()<.5||
           !std::isfinite(travel.back())||!std::is_sorted(crossed.begin(),crossed.end()))return false;
        for(int tick:crossed){
            if(tick<0||tick>steps)return false;
            gates.push_back(tick);levels.push_back(travel[tick]);
        }
        length=travel.back();
        knots.reserve(size_t(steps/stride)+2);
        for(int t=0;;t=std::min(t+stride,steps)){
            auto pose=run.poseAt(t);auto input=run.applied(std::min(t,steps-1));
            const int a=std::max(0,t-25),b=std::min(steps,t+25);
            double power=0.,brake=0.,park=0.;
            for(int j=a;j<b;++j){
                auto u=run.applied(j);power+=u.power;brake+=u.brake;park+=u.park;
            }
            knots.push_back({(pose.pose*V{spec::base*.5,0,0}).flat(),travel[t],abs(pose.velocity),power/(b-a),brake/(b-a),park/(b-a),t,input.gear});
            if(t==steps)break;
        }
        // Keep the first distance of each sustained change of pedal or
        // change of gear. Very short corrections still appear in the bars.
        for(size_t i=1;i<knots.size();++i){
            auto& k=knots[i];
            bool gear=knots[i-1].gear!=k.gear;
            if(!gear&&k.foot()==knots[i-1].foot())continue;
            size_t end=i+1;
            while(end<knots.size()&&end<i+9&&knots[end].foot()==k.foot())++end;
            if(gear||end-i>=8)change.push_back(i);
        }
        // Chevrons are anchored to the reference, so they never scroll
        // with the player's camera. Orient them in the direction of travel.
        paint.reserve(size_t(length/3.)+3);
        for(double s=1.6;s<length-.4;){
            auto q=at(s);auto a=at(s-.42),b=at(s+.42);
            V v=b.at-a.at;
            if(norm2(v)>.04&&a.gear==b.gear)paint.push_back({q.at,unit(v),s,q.foot(),q.gear<0});
            s+=clamp(2.5+.09*q.speed,2.5,6.2);
        }
        event=id;
        return true;
    }
    // Match position, not elapsed time. The previous checkpoint limits
    // jumps across laps and the local distance term separates overlapping
    // or reversing paths. Staying parked cannot advance the instructions.
    Fix sample(const Game& g)const{
        Fix f;
        const auto& a=g.attempt;
        if(!ready()||!g.chasing()||event!=a.selected||g.progress.result.ended||g.reviewing)return f;
        size_t passed=std::min(gates.size(),a.crossed.size());
        double start=passed?levels[passed-1]:0.;
        double left=passed<levels.size()?levels[passed]:length;
        double travelled=g.progress.distance-(passed?a.distanceAt(a.crossed[passed-1]):0.);
        double guess=clamp(start+travelled,start,left);
        size_t low=locate(std::max(start-.9,guess-12.));
        size_t high=locate(std::min(left+1.,guess+12.));
        V center=series::Attempt::center(g.car);
        double best=1.e30;
        double error=0.;
        for(size_t i=low?low-1:0;i<=high&&i+1<knots.size();++i){
            const auto& k=knots[i];const auto& b=knots[i+1];
            V edge=b.at-k.at;
            double u=norm2(edge)>.0000001?sat(dot(center-k.at,edge)/norm2(edge)):0.;
            double delta=norm2(center-(k.at+edge*u));
            double e=delta+.024*sq(mix(k.metres,b.metres,u)-guess);
            if(g.gear!=k.gear)e+=.8;
            if(e<best){
                best=e;error=delta;f.here=blend(k,b,u);f.valid=true;
            }
        }
        if(!f.valid)return f;
        f.gap=sqrt(error);
        auto m=locate(f.here.metres);
        for(auto i=std::upper_bound(change.begin(),change.end(),m);i!=change.end();++i){
            auto& k=knots[*i];
            if(k.foot()==f.here.foot()&&k.gear==f.here.gear)continue;
            if(k.foot()==Pedal::Power&&k.gear==f.here.gear)continue;
            // A brief lift as the driver crosses from one pedal to
            // the other must not obscure the approaching brake point.
            if(k.foot()==Pedal::Coast&&k.gear==f.here.gear&&i+1!=change.end()){
                const auto& b=knots[*(i+1)];
                if((b.foot()==Pedal::Brake||b.foot()==Pedal::Park)&&
                   b.gear==k.gear&&b.tick-k.tick<500)continue;
            }
            f.next=k.foot();f.shift=k.gear!=f.here.gear;
            f.toChange=max(0.,k.metres-f.here.metres);
            break;
        }
        return f;
    }
    std::span<const Mark> visible(const Fix& f)const{
        if(!f.valid||paint.empty())return {};
        auto first=std::lower_bound(paint.begin(),paint.end(),f.here.metres-1.,
                                    [](const Mark& m,double d){return m.distance<d;});
        double last=f.here.metres+clamp(25.+f.here.speed*3.1,33.,106.);
        auto end=std::lower_bound(first,paint.end(),last,[](const Mark& m,double d){return m.distance<d;});
        return {first,end};
    }
};
} // namespace pg::gold
