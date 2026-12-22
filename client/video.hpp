#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <istream>
#include <ostream>
#include <utility>
namespace pg::art {
// These choices affect presentation only. The solver, replay, gamepad
// polling and tactile events always run on their own clocks.
struct Quality {
    int scale=100,aa=2,shadows=2,reflections=2,scenery=2;
    constexpr bool operator==(const Quality&)const=default;
    bool valid()const{
        auto tier=[](int v){return v>=0&&v<4;};
        return scale>=50&&scale<=150&&scale%5==0&&aa>=0&&aa<=2&&tier(shadows)&&tier(reflections)&&tier(scenery);
    }
};
inline constexpr std::array<Quality,4> levels={{
    {70,0,0,0,0},{85,1,1,1,1},{100,2,2,2,2},{125,2,3,3,3}
}};
inline constexpr const char* levelNames[]={"Low","Medium","High","Ultra","Custom"};
inline constexpr const char* lightNames[]={"Clear day","Golden hour","Overcast","Blue hour","Moonlight"};
inline constexpr const char* sampleNames[]={"Off","2× MSAA","4× MSAA"};
struct Video {
    Quality quality{};
    int light=0,ev=0;
    bool full=false;
    int resolution=1,rate=1,bloom=1,sharpness=25,vignette=1,monitor=0,hud=100;
    bool timed=false;
    // The chosen scale is always the ceiling. The lower limit is a
    // fraction of it, rounded up to a 5 point step and never below 50.
    int adaptive=0;
    int floorScale()const{
        int fraction=std::array{100,85,70,50}[adaptive];
        return std::max(50,5*((quality.scale*fraction+499)/500));
    }
    bool operator==(const Video&)const=default;
    bool valid()const{
        return quality.valid()&&adaptive>=0&&adaptive<=3&&light>=0&&light<int(std::size(lightNames))&&ev>=-8&&ev<=8&&
               resolution>=0&&resolution<=3&&rate>=0&&rate<=2&&
               bloom>=0&&bloom<=3&&sharpness>=0&&sharpness<=100&&
               vignette>=0&&vignette<=2&&monitor>=0&&monitor<=2&&
               hud>=80&&hud<=115&&hud%5==0;
    }
    int preset()const{
        for(int i=0;i<4;i++)if(quality==levels[i])return i;
        return 4;
    }
    void save(std::ostream& out)const{
        auto& q=quality;
        out<<q.scale<<" "<<q.aa<<" "<<q.shadows<<" "<<q.reflections<<" "<<q.scenery<<" "
           <<light<<" "<<ev<<" "<<full<<" "<<resolution<<" "<<rate<<" "<<bloom<<" "
           <<sharpness<<" "<<vignette<<" "<<monitor<<" "<<hud<<" "<<timed<<" "<<adaptive<<'\n';
    }
    bool load(std::istream& in,bool extension=false){
        Video v;
        auto& q=v.quality;
        if(!(in>>q.scale>>q.aa>>q.shadows>>q.reflections>>q.scenery>>v.light>>v.ev>>
             v.full>>v.resolution>>v.rate>>v.bloom>>v.sharpness>>v.vignette>>v.monitor>>v.hud)||!v.valid())return false;
        int timedValue=0;
        if(extension&&in>>timedValue){
            v.timed=timedValue==1;
            int range=0;
            if((timedValue==0||timedValue==1)&&in>>range&&range>=0&&range<=3)v.adaptive=range;
        }
        *this=v;return true;
    }
    void adjust(int page,int row,int direction){
        auto step=[&](int& v,int count){v=(v+direction+count)%count;};
        if(page==6){
            auto& q=quality;
            switch(row){
            case 0:{
                int index=preset();
                if(index==4)index=direction>0?1:3;
                step(index,4);quality=levels[index];break;
            }
            case 1:q.scale=std::clamp(q.scale+direction*5,50,150);break;
            case 2:step(q.aa,3);break;
            case 3:step(q.shadows,4);break;
            case 4:step(q.reflections,4);break;
            case 5:step(q.scenery,4);break;
            case 6:step(light,int(std::size(lightNames)));break;
            case 7:ev=std::clamp(ev+direction,-8,8);break;
            case 8:{
                int start=adaptive,before=floorScale();
                do{step(adaptive,4);}while(adaptive&&adaptive!=start&&floorScale()==before);
                break;
            }
            }
        }else if(page==7){
            switch(row){
            case 0:full=!full;break;
            case 1:step(resolution,4);break;
            case 2:step(rate,3);break;
            case 3:step(bloom,4);break;
            case 4:sharpness=std::clamp(sharpness+direction*5,0,100);break;
            case 5:step(vignette,3);break;
            case 6:step(monitor,3);break;
            case 7:hud=std::clamp(hud+direction*5,80,115);break;
            case 8:timed=!timed;break;
            }
        }
    }
    int fps()const{return std::array{30,60,120}[rate];}
    int shadowSize()const{return std::array{768,1280,2048,3072}[quality.shadows];}
    int envSize()const{return std::array{112,192,320,512}[quality.reflections];}
    int mirrorSize()const{return std::array{384,512,672,1024}[quality.reflections];}
    int shadowRange()const{return std::array{55,95,142,201}[quality.shadows];}
    double sceneFactor()const{return std::array{.54,.76,1.,1.4}[quality.scenery];}
    double exposure()const{return std::exp2(.25*ev);}
    static std::pair<int,int> size(double w,double h,double multiplier,double maxPixels){
        if(w<2.||h<2.)return {2,2};
        double f=std::min({multiplier,std::sqrt(maxPixels/(w*h)),8192./std::max(w,h)});
        return {std::max(2,2*int(.5*w*f+.00001)),std::max(2,2*int(.5*h*f+.00001))};
    }
    std::pair<int,int> drawableSize(double w,double h)const{
        return size(w,h,1.,std::array{1440000.,2073600.,3686400.,16777216.}[resolution]);
    }
    std::pair<int,int> sceneSize(int w,int h)const{
        return size(w,h,quality.scale*.01,16777216.);
    }
};
} // namespace pg::art
