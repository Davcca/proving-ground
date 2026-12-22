#include "pilot.hpp"
#include "valley.hpp"
#include "chip.hpp"
#include "launch.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void checkSurfaces(std::ofstream& out){
    Mesh m;
    int count=0,tight=0;
    double worst=0.;
    const auto& road=alpine::pass();
    for(auto& o:site().objects)if(o.kind==Solid::Rail||o.kind==Solid::Wall){
        auto r=o.rotation();
        m.clear();
        m.precast(o.center,o.half*2.,0x808080,r);
        V limit{};
        for(auto& vertex:m.vertices){
            V p=r.inv(V(vertex.p)-o.center);
            for(int j=0;j<3;j++){
                limit[j]=max(limit[j],abs(p[j]));
                require(abs(p[j])<=o.half[j]+.00034,"Oversized rail");
            }
            require(vertex.kind==float(Precast)&&abs(norm2(vertex.n)-1.)<.000001,"Material or normal");
            if(vertex.weights>0)require(abs((vertex.weights>>16)*.0005-abs(vertex.u))<.00027,"Form width");
        }
        worst=max(worst,norm(limit-o.half));
        ++count;
        if(size_t(o.id)>=site().passFirst){
            auto f=road.locate(o.center);
            if(f.near(7.)&&road.at(f.s).curve*pg::sign(f.d)<-.018)++tight;
        }
    }
    std::cerr<<count<<" panels, "<<tight<<" striped, extent "<<worst<<" m\n";
    require(count>1000&&tight>0&&worst<.00045,"Rail extent or survey");
    auto tile=chipTile();
    require(tile.size()==chipSize*chipSize*4,"Tile size");
    double avg=0.,var=0.,wrap=0.,interior=0.;
    for(int i=0;i<chipSize*chipSize;i++){
        double t=tile[4*i+2]/255.;
        avg+=t;var+=t*t;
        auto sample=[&](int k){return abs(t-tile[k*4+2]/255.);};
        if(i%chipSize==0)wrap+=sample(i+chipSize-1);else interior+=sample(i-1);
        if(i<chipSize)wrap+=sample(i+chipSize*(chipSize-1));else interior+=sample(i-chipSize);
    }
    wrap/=(2.*chipSize);interior/=(2.*chipSize*(chipSize-1));
    avg/=chipSize*chipSize;var=sqrt(var/(chipSize*chipSize)-avg*avg);
    require(abs(avg-.482)<.018&&var>.115&&abs(wrap-interior)<.022,"Stone coverage or edge");
    std::vector<uint8_t> grain(512*512*4,0);
    tarLines(grain,512);
    int coverage=0;
    for(int i=0;i<512*512;i++)coverage+=grain[i*4+3]>64;
    require(coverage>500&&coverage<7100,"Seam density");
    out<<"Checked "<<count<<" rail and test wall envelopes. Largest difference from the contact box was "
       <<worst*1000.<<" mm across the three axes. The chamfer rounds off the upper "<<31
       <<" mm. There are "<<tight<<" striped sections on the outside of tight bends.\n\n"
       <<"Stone brightness averaged "<<avg<<" with a standard deviation of "<<var<<". The mean step at repeat boundaries was "
       <<wrap<<" compared with "<<interior<<" inside the tile. "<<100.*coverage/(512*512)
       <<"% of the repair tile exceeded one-quarter coverage.\n\n";
}
double reading(const Bitmap& image){
    int w=int(image.width),h=int(image.height);
    int r=max(2,w/384);
    double sum=0.;
    for(int y=h/2-r;y<h/2+r;++y)for(int x=w/2-r;x<w/2+r;++x){
        auto v=&image.bytes[4*(y*w+x)];
        sum+=v[0]*.0722+v[1]*.7152+v[2]*.2126;
    }
    return sum/(4*r*r);
}
enum class Test { Dark,Lit,LeftOut,RightOut,BothOut,Fading,Tilt,Clouded,Offset,Count };
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/roadside";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(4)<<"# Roadside materials and lamp aim\n\n";
            checkSurfaces(out);
            auto struck=std::make_unique<Car>();
            Launch test{ImpactCase::Corner};test.kmh=test.reference();
            test.position(*struck);
            for(int k=0;k<250;k++)struck->step(Launch::neutral);
            auto& damage=struck->state.shell.impactFrame;
            require(struck->healthy()&&damage.hit()&&damage.mounts[0].disconnected&&
                    !damage.mounts[1].disconnected,"Offset strike should sever only the left circuit");
            out<<"The two timing posts are viewed from 32 m up and down the road. Each cell gives the mean weighted RGB code "
               <<"at the centre of one reflector on a 0 to 255 scale. This is a relative screen test. "
               <<"The loss, tilt and fade cases isolate one variable on the parked car. "
               <<"For the last column the game ran a "<<test.kmh<<" km/h offset impact for half a second. "
               <<"We copied just its front lamp cracks and bracket states into the same stationary scene. "
               <<"The left circuit opened "<<(damage.mounts[0].disconnected-damage.contactTime)*1000.<<" ms after contact.\n\n"
               <<"| View | Post | Off | On | Left out | Right out | Both out | Half fade | Tilt | Cracked | After impact |\n"
               <<"|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
            auto obj=std::make_unique<Pilot>();
            auto& p=*obj;auto& g=p.game;
            auto& road=alpine::pass();
            int w=argc>2?atoi(argv[2]):1152,h=w*9/16;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            size_t samples=0;
            auto shot=[&](std::string title,double s,int hand,int light,Weather sky,Test mode,V target={},V eye={}){
                @autoreleasepool{
                    p.enter(Screen::Drive);
                    p.config.view=0;p.config.video.quality=levels[2];p.config.video.light=light;
                    g.setup.road.weather=sky;
                    g.restart(Mode::Free,Location::NorthPass);
                    auto a=road.at(s);
                    g.car.place(a.at.flat(),angle(a.dir*hand),0.);
                    auto& b=g.car.state;
                    b.clock=1.;b.lighting.beam=mode==Test::Dark?Lighting::Off:Lighting::Dipped;
                    auto& hit=b.shell.impactFrame;
                    if(mode==Test::LeftOut||mode==Test::BothOut||mode==Test::Fading)hit.mounts[0].disconnected=.2;
                    if(mode==Test::RightOut||mode==Test::BothOut)hit.mounts[1].disconnected=.2;
                    if(mode==Test::Fading)hit.mounts[1].disconnected=.9905;
                    if(mode==Test::Tilt)hit.mounts[0].angle=hit.mounts[1].angle=.32;
                    if(mode==Test::Clouded)hit.lamps={.84,.84};
                    if(mode==Test::Offset){
                        hit.lamps=damage.lamps;
                        for(int i=0;i<2;++i)hit.mounts[i]=damage.mounts[i];
                    }
                    p.hideHUD=true;p.noticeLeft=0;p.resetFrame();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    if(norm2(target)>0.){
                        bool close=norm2(eye)>0.;
                        f.camera.position=close?eye:a.at+Z*1.22+a.dir*(2.5*hand);
                        f.camera.target=target;f.camera.view=5;f.camera.fov=close?32.:23.;
                    }
                    auto before=g.car.hash();
                    renderer.survey(Renderer::ScenePath::Live);
                    auto image=renderer.capture(g,f,w,h);
                    auto range=renderer.sampleReflections();
                    if(title.size())image.png(dir/(title+".png"));
                    require(before==g.car.hash()&&!range.invalid&&range.readings>0,"Draw or reflection");
                    samples+=range.readings;
                    return reading(image);
                }
            };
            constexpr double line=alpine::lowLine;
            auto origin=road.at(line);
            int pairs=0;
            auto& map=site();
            for(auto& o:map.objects){
                if(o.kind!=Solid::Bollard||size_t(o.id)<map.passFirst||abs(road.locate(o.center).s-line)>1.)continue;
                V head=o.center+Z*(o.half.z-.154);
                int side=pg::sign(dot(head-origin.at,left(origin.dir)));
                for(int dir:{-1,1}){
                    bool onLeft=side*dir>0;
                    out<<"| "<<(dir>0?"Uphill":"Downhill")<<" | "<<(onLeft?"Left":"Right")<<" |";
                    std::array<double,int(Test::Count)> q{};
                    for(int l=0;l<int(Test::Count);l++){
                        std::string file=dir>0&&onLeft&&(l<2||Test(l)==Test::Offset)?"post-"+std::to_string(l):"";
                        q[l]=shot(file,line-32.*dir,dir,3,Weather::Clear,Test(l),head-o.rotation().a*(o.half.x*dir));
                        out<<" "<<q[l]<<" |";
                    }
                    out<<"\n";out.flush();
                    auto [off,on,a,b,none,fade,tilt,cracked,hit]=q;
                    require(on>off+75.&&abs(none-off)<.2,"A disconnected pair still lit the post");
                    require(on>max(a,b)+2.&&min(a,b)>off+15.,"Lamp not independent");
                    require(onLeft?b>a+.6:a>b+.6,"Left and right contributions were swapped");
                    require(fade>off+12.&&fade<a-5.,"Midpoint of wire cutoff");
                    require(tilt<off+1.&&cracked>off+12.&&cracked<on-35.,"Actuation or cracking");
                    require(hit>off+14.&&hit<=a+.2&&hit<on-3.,"Damaged side illuminated the road");
                    pairs++;
                }
            }
            require(pairs==4,"Missing timing posts");
            auto i=std::find_if(map.objects.begin()+map.passFirst,map.objects.end(),[](auto& o){
                return o.kind==Solid::Rail&&o.center.z>17.;
            });
            require(i!=map.objects.end(),"Missing parapet");
            auto point=road.locate(i->center);
            auto t=i->center+i->rotation().c*.13;
            V eye=t-i->rotation().b*(pg::sign(point.d)*1.98)-i->rotation().a*1.8+Z*.46;
            shot("form",point.s-6.,1,0,Weather::Clear,Test::Lit,t,eye);
            shot("rain",point.s-6.,1,2,Weather::Rain,Test::Lit,t,eye);
            shot("ascent",320.,1,3,Weather::Clear,Test::Lit);
            shot("dark",320.,1,3,Weather::Clear,Test::Dark);
            shot("corner",3250.,1,0,Weather::Clear,Test::Lit);
            shot("reflectors",3250.,1,3,Weather::Clear,Test::Lit);
            shot("summit",8233.,1,0,Weather::Clear,Test::Lit);
            shot("snow",5132.,-1,2,Weather::Snow,Test::Lit);
            out<<"\n"<<samples<<" raw reflection colour values read back without a non-finite value or an out-of-range highlight. "
               <<"The simulation state stayed unchanged across all captures.\n\nPASS\n";
            out.close();require(bool(out),"No roadside report");
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
