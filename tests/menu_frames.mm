#include "pilot.hpp"
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const std::string& note){if(!ok)throw std::runtime_error(note);}
void test(fs::path dir,int w){
    auto owner=std::make_unique<Pilot>();
    auto& p=*owner;
    Renderer r(MTLCreateSystemDefaultDevice(),"client/road.metal");
    std::ofstream out(dir/"report.md");
    out<<"# Menus on repeated frames\n\n";
    int h=w*9/16,n=0;
    auto visit=[&](const std::string& name){
        @autoreleasepool{
            auto old=p.paintedMenus;
            auto hash=p.game.car.hash();
            auto f=p.frame(double(w)/h);p.present(r,w,h);
            require(p.paintedMenus==old+1,name+" did not repaint");
            auto bitmap=p.canvas->bytes;
            auto hits=p.hits;
            require(!hits.empty(),name+" has no controls");
            for(int i=0;i<24;i++){
                p.time+=1./60.;
                p.frame(double(w)/h);p.present(r,w,h);
            }
            require(p.paintedMenus==old+1&&p.hits.size()==hits.size()&&bitmap==p.canvas->bytes,
                    name+" unnecessarily redrawn");
            p.lastMenu=-1;
            p.present(r,w,h);
            require(bitmap==p.canvas->bytes&&p.hits.size()==hits.size(),name+" disagrees with a clean render");
            for(size_t i=0;i<hits.size();i++){
                auto a=hits[i],b=p.hits[i];
                auto u=a.area,v=b.area;
                require(a.kind==b.kind&&a.index==b.index&&u.x==v.x&&u.y==v.y&&u.w==v.w&&u.h==v.h,
                        name+" changed a hit box");
            }
            require(p.game.car.hash()==hash,"Menu changed the car");
            ++n;
            out<<"- "<<name<<" retained "<<hits.size()<<" controls.\n";
            if(name=="Full map"||name=="Quarry"||name=="North Pass"||name=="Pause"||name=="Events"){
                r.capture(p.game,f,w,h).png(dir/(name+".png"));
            }
        }
    };
    p.tap(Key::Map);
    p.chooseStation(stationIndex(Location::Straight));
    p.time=0.;
    visit("Full map");
    require(p.mapPin.has_value(),"Missing animated pin");
    auto f=p.frame(double(w)/h);
    p.time=.5*pg::pi/3.;p.present(r,w,h);
    auto large=r.capture(p.game,f,w,h);
    auto paints=p.paintedMenus;
    p.time=1.5*pg::pi/3.;p.present(r,w,h);
    auto small=r.capture(p.game,f,w,h);
    require(p.paintedMenus==paints,"Marker caused a whole-map update");
    int inside=0,outside=0;
    V pin=*p.mapPin;
    for(int y=0;y<h;y++)for(int x=0;x<w;x++){
        int id=(y*w+x)*4;
        int change=0;
        for(int j=0;j<3;j++)change=max(change,abs(int(large.bytes[id+j])-int(small.bytes[id+j])));
        if(change>10){
            double dx=(x+.5)*p.width/w-pin.x,dy=(y+.5)*p.height/h-pin.y;
            if(sq(dx)+sq(dy)<sq(22.))inside++;else outside++;
        }
    }
    out<<"- "<<inside<<" pixels pulsed inside the pin and "<<outside<<" elsewhere above 10/255.\n";
    require(inside>16&&outside<=4,"The marker moved, froze or affected unrelated pixels");
    p.tap(Key::W);visit("Weather");
    p.tap(Key::One);visit("ABS");
    p.tap(Key::Two);visit("Traction");
    p.tap(Key::Space);visit("Start type");
    p.adjustEntry(1);visit("Speed");
    p.tap(Key::D);visit("Line");
    p.gamepad=true;visit("Controller hints");
    p.gamepad=false;visit("Keyboard hints");
    p.notify("Lane test",2.);visit("Notice");
    p.notify("A second test",2.);visit("Replacement notice");
    p.noticeLeft=0.;visit("Notice dismissed");
    bool clicked=false;
    for(auto button:p.hits)if(button.kind==Click::Place&&button.index==quarryFirst){
        auto a=button.area;
        p.mouse(a.x+a.w*.5,a.y+a.h*.5,1);
        clicked=true;break;
    }
    require(clicked&&p.station==quarryFirst,"Old click target");
    visit("Quarry");
    require(!p.mapPin,"Stale pin on the Quarry");
    p.chooseStation(loopFirst);visit("High Loop");
    p.tap(Key::D);visit("Suspension");
    p.chooseStation(northFirst);visit("North Pass");
    p.tap(Key::Reverse);visit("Sectors");
    p.tap(Key::Back);visit("Return to pass");
    p.enter(Screen::Home);
    p.tap(Key::Events);visit("Events");
    p.tap(Key::Down);visit("Event selection");
    p.tap(Key::PaintPlus);visit("Change chapter");
    p.tap(Key::Back);p.tap(Key::W);
    require(p.screen==Screen::Drive,"Drive");
    p.present(r,w,h);p.tap(Key::Back);visit("Pause");
    p.tap(Key::Down);visit("Pause selection");
    int old=w;w=h;h=old;visit("Rotate");
    Bitmap other(4,4);
    r.hud(other);visit("Restore after another overlay");
    out<<"\n"<<n<<" screens checked across "<<n*24<<" idle frames. Full redraws kept their exact pixels, "
       <<"click regions and vehicle hashes.\n";
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/menu-frames";
            fs::create_directories(dir);
            test(dir,argc>2?atoi(argv[2]):1152);
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
