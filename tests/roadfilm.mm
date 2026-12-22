#include "pilot.hpp"
#include "roadfilm.hpp"
#include "lane_driver.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){
    if(!ok)throw std::runtime_error(why);
}
// Count only changes well above subpixel and last-bit lighting noise.
size_t changed(const Bitmap& a,const Bitmap& b,bool panelsOnly=false){
    require(a.width==b.width&&a.height==b.height,"Image sizes differ");
    size_t altered=0;
    for(size_t i=0;i<a.bytes.size();i+=4){
        // The middle of these two fixed side views contains the doors,
        // sills and arches. The history also controls airborne dust and
        // tracks, so exclude the road behind and underneath the car.
        if(panelsOnly){
            size_t x=i/4%a.width,y=i/4/a.width;
            if(x<a.width/5||x>=4*a.width/5||y<a.height/3||y>=a.height*7/10)continue;
        }
        int d=0;
        for(int j=0;j<3;j++)d=std::max(d,std::abs(int(a.bytes[i+j])-int(b.bytes[i+j])));
        altered+=d>15;
    }
    return altered;
}
void controlled(){
    auto state=std::make_unique<State>();
    std::deque<Trail> t;
    auto film=[&](uint64_t tick,Weather w=Weather::Clear){
        state->tick=tick;state->clock=tick*spec::tick;
        return roadFilm(t,*state,w);
    };
    auto add=[&](Surface road,int wheel,int n,bool spinning=false){
        for(int j=0;j<n;j++){
            Trail p;
            p.tick=t.empty()?10:t.back().tick+10;
            p.material=road;p.wheel=wheel;
            if(!spinning){p.b={.36,0.,0.};p.darkness=.83;}
            p.throwAmount=.68;
            t.push_back(p);
        }
    };
    add(Surface::Dry,1,100);
    require(film(1000)==RoadFilm{},"Dry slip left dirt");
    add(Surface::Mud,0,100,true);
    auto start=film(2000);
    require(start[0][0].mud>.38&&start[0][0].water>0.,"Stationary wheelspin lost");
    require(start[0][1]==Residue{}&&start[0][2]==Residue{}&&start[0][3]==Residue{},"Spin crossed to another corner");
    require(film(12200,Weather::Downpour)[0][0].mud==0.&&film(12200)[0][0].mud>.38,"Rain did not clear the paint");
    require(film(62001)==RoadFilm{},"Residue outlived its history");
    auto& frame=state->shell.impactFrame;
    constexpr int door=int(Panel::LeftFront);
    frame.parts[door].free=2001*spec::tick;
    frame.moving=panelBit(Panel::LeftFront);
    add(Surface::Water,0,100);
    auto rinsed=film(3000);
    require(rinsed[0][0].mud<.01&&rinsed[0][0].water>.5,"Incorrect rinse");
    require(rinsed[door][0].mud==start[door][0].mud,"A car washed a panel it left behind");
    add(Surface::Snow,0,150);add(Surface::Rock,3,200);
    auto next=film(6500);
    require(next[0][0].snow>.8&&next[0][3].dust>.65,"Material transfer missing");
    require(next[door][0].snow==0.&&next[door][3].dust==0.,"Loose door collected new spray");
    require(next[int(Panel::Nose)]==next[0],"Attached panel lost material");
    require(film(2000)==start,"A later crossing changed a previous frame");
    require(film(70000)==RoadFilm{},"Old tracks still visible");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/film";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            controlled();
            auto owner=std::make_unique<Pilot>(dir);
            Pilot& p=*owner;Game& g=p.game;
            Renderer r(MTLCreateSystemDefaultDevice(),"client/road.metal");
            g.restart(Mode::Free,Location::Pits);
            for(int i=0;i<10;i++)g.tick({0.,0.,0.,0.,true});
            p.present(r,1280,720);
            auto shot=[&](const std::string& label,int view,V from,V to,double fov=28.){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto pose=g.shown().frame();
                    Frame f;f.hud=false;f.paint=0xd4e1e9;f.now=g.shown().state.clock;f.cabinPage=0;
                    f.camera={pose*from,pose*to,Z,fov};
                    f.camera.view=view;f.camera.near=.023;f.camera.raise=.071;
                    f.video.quality=levels[2];
                    auto b=r.capture(g,f,1280,720);
                    if(!label.empty())b.png(dir/(label+".png"));
                    require(hash==g.shown().hash(),"Rendering changed the solved car");
                    return b;
                }
            };
            V center{1.38,0.,.76},eye{1.38,-8.,1.4},seat{.715,.028,1.192},forward{3.99,.2,.79};
            auto side=shot("side",3,eye,center,22.);
            auto outside=shot("action",5,eye,center,22.);
            auto witness=shot("witness",Camera::cabinObserver,seat,forward,63.);
            auto exterior=shot("",5,seat,forward,63.);
            auto through=shot("",Camera::cabinObserver,eye,center,22.);
            size_t diff=changed(side,outside),missing=changed(through,outside),inside=changed(witness,exterior);
            out<<"# Glass and tire spray\n\n"
               <<"At a fixed side view the orbit and action cameras differ by "<<diff<<" pixels. Applying the cabin camera at the same exterior position changes "<<missing
               <<". At the rear observer seat, switching to exterior glazing changes "<<inside
               <<". All counts use a change over 15 levels in at least one 8-bit RGB channel at 1280 × 720.\n\n";
            out.flush();
            require(diff<=10&&missing>15000&&inside>15000,"Glass is missing or the observer view is tinted");
            auto panels=[&]{return roadFilm(g.run.trails(),g.shown().state,g.shown().spec.road.weather);};
            out<<"The table shows the accumulated fraction per corner before the paint shader applies its height and texture masks. Pixel changes compare the central side panels with and without contact history.\n\n"
               <<"| Lane | Seconds | FL | FR | RL | RR | Changed pixels, left | Right |\n"
               <<"|:--|--:|--:|--:|--:|--:|--:|--:|\n"<<std::fixed<<std::setprecision(3);
            for(int id:{9,10,11}){
                const auto& preset=builder::preset(id);
                builder::demo::stage(g,preset);
                int ticks=id==11?2101:5532;
                for(int i=0;i<ticks;i++)g.tick(builder::demo::controls(g,id));
                auto finish=g.car.hash();
                auto film=panels();
                for(int i=0;i<4;i++){
                    const auto& q=film[0][i];
                    require(q.amount()<=1.000001&&q.water>=0.&&q.water<=1.,"Layer out of range");
                    if(id==9)require(q.snow>.83&&q.dust+q.mud==0.,"Snow failed");
                    if(id==10)require(q.mud>.58&&q.snow+q.dust==0.,"Mud failed");
                    if(id==11)require(i%2?q==Residue{}:q.dust>.18,"Split crossed from gravel onto dry pavement");
                }
                std::string name=std::to_string(id);
                V leftEye{.54,6.15,1.8},rightEye{.54,-6.15,1.8};
                auto left=shot(name+"-left",5,leftEye,center),right=shot(name+"-right",5,rightEye,center);
                g.review(true);g.seek(0);
                require(panels()==RoadFilm{},"Future spray appeared in rewind");
                g.seek(ticks);
                require(panels()==film&&g.shown().hash()==finish,"Rewind changed spray");
                g.review(false);
                require(g.save()&&g.load()&&panels()==film&&g.shown().hash()==finish,"Reload changed spray");
                fs::remove(g.saveFile());
                auto after=shot("",5,leftEye,center);
                require(changed(left,after)<16,"Reload produced different paint");
                g.run.begin(g.car);
                size_t dl=changed(left,shot(name+"-clean",5,leftEye,center),true);
                size_t dr=changed(right,shot("",5,rightEye,center),true);
                out<<"| "<<builder::recipes[id].name<<" | "<<g.car.state.clock<<" |";
                for(auto& q:film[0])out<<' '<<q.amount()<<" |";
                out<<' '<<dl<<" | "<<dr<<" |\n";out.flush();
                require(dl>500&&(id==11?dr<dl/10:dr>500),"Paint pixels did not match contact side");
            }
            out<<"\nEach drive returned to clean paint on rewind and restored its previous appearance on seek and disk reload. "
               <<"Isolated samples also checked spinning in place, washing off in water, drying, a detached door, wind-down in heavy rain and the two-minute history limit. "
               <<"These are cosmetic coverage estimates derived from simulated tire contact. They do not measure displaced mass.\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
