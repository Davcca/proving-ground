#include "pilot.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
constexpr int width=1280,height=720;
constexpr double lensFOV=40.,altitude=14.,x0=1220.,distanceToPole=10.;
double luma(const Bitmap& b,double x,double y){
    double scale=.5*height/(altitude*std::tan(.5*lensFOV*deg));
    int cx=int(width*.5+x*scale),cy=int(height*.5-y*scale);
    double sum=0.;
    for(int j=cy-4;j<=cy+4;j++)for(int i=cx-4;i<=cx+4;i++){
        auto pixel=&b.bytes[4*(j*width+i)];
        sum+=pixel[0]*.0722+pixel[1]*.7152+pixel[2]*.2126;
    }
    return sum/81.;
}
enum Switch{Off,Both,Left,Right,High,Failed};
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/lamps";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(3);
            auto obj=std::make_unique<Pilot>();
            auto& p=*obj;
            auto& g=p.game;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto shot=[&](std::string title,double y,Switch lamps,int setting=2,double heading=0.,bool chase=false,int sky=3,double x=x0,double range=distanceToPole){
                @autoreleasepool{
                    p.enter(Screen::Drive);
                    auto& video=p.config.video;
                    video.quality=levels[2];video.light=sky;video.quality.shadows=setting;
                    video.bloom=0;video.vignette=0;video.sharpness=0;
                    g.restart(Mode::Free,Location::Pole);
                    g.car.place({x-range-3.037,y},heading,0.);
                    auto& b=g.car.state;b.clock=1.;b.lighting.beam=lamps==Off?Lighting::Off:(lamps==High||lamps==Failed)?Lighting::High:Lighting::Dipped;
                    auto& hit=b.shell.impactFrame;
                    if(lamps==Left||lamps==Failed)hit.mounts[1].disconnected=.2;
                    if(lamps==Right||lamps==Failed)hit.mounts[0].disconnected=.2;
                    p.hideHUD=true;p.noticeLeft=0;p.resetFrame();p.config.view=0;
                    auto f=p.frame(double(width)/height);p.present(renderer,width,height);
                    if(!chase){
                        auto& c=f.camera;
                        c={};c.position={x,y,altitude};c.target={x,y,0.};c.up=Y;
                        c.view=5;c.fov=lensFOV;
                    }
                    auto before=g.car.hash();
                    renderer.survey(Renderer::ScenePath::Live);
                    auto image=renderer.capture(g,f,width,height);
                    require(before==g.car.hash(),"Lighting changed the car");
                    if(title.size())image.png(dir/(title+".png"));
                    return image;
                }
            };
            out<<"# Projected headlights\n\nTwo lamps 10 m from the wall or pole. Each reading is the change in displayed luminance over a 9 by 9 pixel patch at a surveyed point on the pavement, relative to lights off. Units are display values out of 255. No bloom, sharpening or vignette.\n\n"
               <<"| Shadows | Light | Approach | Behind wall | Behind pole, left | Centre | Behind pole, right |\n"
               <<"|---|---|---:|---:|---:|---:|---:|\n";
            auto wall=shot("wall-dark",310.,Off),pole=shot("pole-dark",230.,Off);
            bool pass=true;
            for(int q=0;q<4;q++){
                auto tag=std::to_string(q);
                auto lit=shot("wall-"+tag,310.,Both,q);
                double near=luma(lit,-3.,0.)-luma(wall,-3.,0.);
                double far=luma(lit,5.,0.)-luma(wall,5.,0.);
                for(auto lamp:{Both,Left,Right}){
                    auto name=lamp==Left?"Left":lamp==Right?"Right":"Both";
                    auto im=shot("pole-"+tag+"-"+name,230.,lamp,q);
                    auto contrast=[&](double y){return luma(im,5.,y)-luma(pole,5.,y);};
                    double shift=.685*5./distanceToPole;
                    double a=contrast(shift),b=contrast(0.),c=contrast(-shift);
                    out<<"| "<<levelNames[q]<<" | "<<name<<" | "<<near<<" | "<<far<<" | "<<a<<" | "<<b<<" | "<<c<<" |\n"<<std::flush;
                    pass&=near>16.&&abs(far)<2.&&b>12.;
                    if(lamp==Left)pass&=a>b*.60&&c<b*.19;
                    if(lamp==Right)pass&=c>b*.60&&a<b*.19;
                    if(lamp==Both)pass&=a<b*.86&&c<b*.86&&a>b*.19&&c>b*.19;
                }
            }
            shot("approach",230.,Both,2,0.,true);
            auto first=shot("moon-pole",230.,Both,2,0.,false,4);
            auto night=shot("moon-off",230.,Off,2,0.,false,4);
            auto pitch=shot("mast",1118.,Off,2,0.,false,4,363.);
            auto middle=shot("between",1118.,Off,2,0.,false,4,410.);
            int count=0;
            for(auto& post:site().structures)if(post.type==Furnishing::Lighting){
                require(post.p==V{175.+94.*count,1141.,0.},"Check mast row");
                ++count;
            }
            double lit=luma(pitch,0.,-2.),gap=luma(middle,0.,-2.);
            double hit=luma(first,5.,0.)-luma(night,5.,0.);
            out<<"\n"<<count<<" lighting masts. Luminance near a mast "<<lit<<" and halfway to the next mast "<<gap
               <<". Moonlight headlamp contribution along the clear ray "<<hit<<".\n";
            pass&=count==18&&lit>gap+17.&&gap>3.&&hit>25.;
            auto optic=[&](Switch s,std::string name){return luma(shot("range-"+name,310.,s,2,0.,false,4,1190.,108.),0.,0.);};
            double low=optic(Both,"dipped"),high=optic(High,"high"),broken=optic(Failed,"damaged");
            auto blocked=shot("wall-high",310.,High);
            double leak=luma(blocked,5.,0.)-luma(wall,5.,0.);
            out<<"\nAt 108 m under moonlight, dipped "<<low<<", high "<<high<<", both mounts disconnected "
               <<broken<<". High beam contribution 5 m behind the wall "<<leak<<".\n"<<std::flush;
            pass&=high>low+9.&&abs(low-broken)<2.&&abs(leak)<2.;
            // The camera is beyond the nose and pitched up by 1.5 degrees.
            // No visible part of the car crosses the sampled ray. Repeat
            // beyond an opaque wall and with broken headlamp wiring.
            auto air=[&](Switch s,std::string name,Weather weather,bool block=false,int glow=0,int light=4){
                @autoreleasepool{
                    g.setup.road.weather=weather;
                    g.restart(Mode::Free,block?Location::Pole:Location::Straight);
                    g.car.place({block?1206.963:313.,block?310.:1060.},0.,0.);
                    auto& b=g.car.state;b.clock=26.;
                    b.lighting.beam=s==Off?Lighting::Off:s==Both?Lighting::Dipped:Lighting::High;
                    auto& m=b.shell.impactFrame.mounts;
                    if(s==Failed||s==Right)m[0].disconnected=1.;
                    if(s==Failed||s==Left)m[1].disconnected=1.;
                    p.config.video.bloom=glow;p.config.video.light=light;
                    p.resetFrame();
                    auto f=p.frame(double(width)/height);p.present(renderer,width,height);
                    auto& c=f.camera;
                    c={};c.view=5;c.up=Z;c.fov=52.;
                    if(glow){
                        c.position={324.,1060.,.86};c.target={316.,1060.,.68};
                    }else{
                        c.position=block?V{1224.,310.,1.02}:V{317.9,1060.,1.02};
                        c.target=c.position+V{36.1,0.,.95};
                    }
                    auto before=g.car.hash();
                    renderer.survey(Renderer::ScenePath::Live);
                    auto image=renderer.capture(g,f,width,height);
                    require(before==g.car.hash(),"Atmospheric lighting changed the car");
                    image.png(dir/("air-"+name+".png"));
                    return image;
                }
            };
            auto dry=Weather::Clear,fog=Weather::Frost;
            auto off=luma(air(Off,"off",fog),0.,0.);
            auto dip=luma(air(Both,"dipped",fog),0.,0.);
            auto main=luma(air(High,"high",fog),0.,0.);
            auto fail=luma(air(Failed,"damaged",fog),0.,0.);
            auto behind=luma(air(High,"block",fog,true),0.,0.)-luma(air(Off,"dark",fog,true),0.,0.);
            auto above=luma(air(High,"clear",dry),0.,0.)-luma(air(Off,"clear-off",dry),0.,0.);
            out<<"\nCamera 1.86 m in front of the lamps, 1.5 degrees above horizontal in freezing fog. Centre luminance with lamps off "
               <<off<<", dipped "<<dip<<", high "<<main<<", disconnected "<<fail<<". Change with high beams on the far side of a solid wall "
               <<behind<<". Change in clear weather "<<above<<".\n"<<std::flush;
            pass&=main>dip+7.&&main>off+10.&&abs(fail-off)<1.&&abs(behind)<1.&&abs(above)<1.;
            auto look=air(High,"front",dry,false,2);
            auto dark=air(Failed,"front-dark",dry,false,2);
            auto left=air(Left,"front-left",dry,false,2);
            auto right=air(Right,"front-right",dry,false,2);
            auto patch=[&](const Bitmap& image,int side){
                double added=0.;
                for(int y=height/2-24;y<height/2+24;++y)for(int x=32;x<92;++x){
                    auto i=4*(width*y+width/2+side*x);
                    added+=std::max(0,int(image.bytes[i])-int(dark.bytes[i]));
                }
                return added;
            };
            for(int sign:{-1,1}){
                double sum=patch(look,sign),a=patch(left,sign),b=patch(right,sign);
                out<<"\n"<<(sign>0?"Right":"Left")<<" half of front view. Blue channel sum over dark baseline. Both "<<sum
                   <<", left only "<<a<<", right only "<<b<<".\n";
                pass&=sum>6500.&&(sign>0?a:b)>sum*.90&&(sign>0?b:a)<sum*.035;
            }
            g.setup.road.weather=Weather::Clear;
            g.restart(Mode::Free,Location::Straight);
            p.enter(Screen::Drive);
            auto toggle=[&](unsigned short code){
                p.bindings.physical(p,code,true,false);
                g.tick({0.,.20});
                p.bindings.physical(p,code,true,true);
                for(int i=1;i<200;++i)g.tick({0.,.20});
                p.bindings.physical(p,code,false,false);
            };
            toggle(42);
            require(g.car.state.lighting.high()&&g.run.size()==200,"Keyboard high beams");
            toggle(42);
            require(g.car.state.lighting.beam==Lighting::Dipped,"Second press dips the beams");
            toggle(42);
            toggle(39);
            require(g.car.state.lighting.dark(),"Lamp switch turns off high beams");
            require(g.run.save(dir/"beam.pgr"),"Save light changes");
            auto line=std::make_unique<Recording>();
            auto copy=std::make_unique<Car>();
            require(line->load(dir/"beam.pgr")&&line->size()==800&&line->finalHash()==g.car.hash(),"Reload light changes");
            for(int i:{700,200,401,0,400,600,800,201,1,601}){
                line->seek(*copy,i);
                auto expected=i==0?Lighting::Dipped:i<=200?Lighting::High:i<=400?Lighting::Dipped:i<=600?Lighting::High:Lighting::Off;
                require(copy->state.lighting.beam==expected,"Seek across light change");
            }
            out<<"\nFour switches through the keyboard, 800 saved steps, ten seeks, same end hash.\n";
            out<<"\n"<<(pass?"PASS":"FAIL")<<"\n";
            return pass?0:1;
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
