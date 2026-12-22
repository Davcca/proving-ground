#include "recipes.hpp"
#include "crash.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "tour.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <thread>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
namespace {
using K=Key;
using S=Screen;
using B=PadKey;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

void optics(std::ofstream& out){
    double high=0.,off=0.,sx=0.,sy=0.,jx=0.,jy=0.;
    size_t probes=0;
    for(int ratio=0;ratio<int(photo::ratios.size());++ratio){
        photo::Setup settings;
        settings.ratio=ratio;
        for(int mm:{16,42,87,200}){
            settings.lens=mm;
            Camera c{{618.25,163.17,2.4},{620.71,161.45,.002},unit({.3,.4,.98}),settings.fov()};
            double aspect=settings.aspect();
            auto [w,h]=settings.size(3840);
            verify(w<=3840&&h<=3840&&abs(double(w)/h-aspect)<.001,"Wrong sensor");
            V f=unit(c.target-c.position),r=unit(cross(f,c.up)),u=unit(cross(r,f));
            double ty=tan(c.fov*.5*deg);
            auto ndc=[&](Camera l,V pt){
                V d=pt-l.position;
                double z=dot(d,unit(l.target-l.position));
                return V{dot(d,r)/(z*ty*aspect)+l.shift,dot(d,u)/(z*ty)+l.raise,0};
            };
            for(double focus:{.2,2.,18.,170.}){
                for(int i=0;i<192;++i){
                    auto ray=photo::Ray::sample(i);
                    if(ratio==0&&mm==16&&focus==.2){
                        sx+=ray.x;sy+=ray.y;jx+=ray.jx;jy+=ray.jy;
                    }
                    verify(sq(ray.x)+sq(ray.y)<1.&&abs(ray.jx)<=.5&&abs(ray.jy)<=.5,"Out of sensor");
                    auto lens=ray.lens(c,aspect,focus,.016,w,h);
                    V jitter{2.*ray.jx/w,2.*ray.jy/h,0.};
                    for(int j:{-1,0,1})for(int k:{-1,0,1}){
                        V pt=c.position+f*focus+(r*(j*.68*aspect)+u*(k*.72))*ty*focus;
                        auto drift=ndc(lens,pt)-ndc(c,pt)-jitter;
                        high=max(high,norm(drift)*max(w,h)*.5);
                        ++probes;
                    }
                    V q=c.position+f*focus*.4;
                    off=max(off,norm(ndc(lens,q)-ndc(c,q)-jitter));
                }
            }
        }
    }
    verify(high<1.e-6&&off>.01&&abs(sx)+abs(sy)+abs(jx)+abs(jy)<1.e-12,"Incorrect focus convergence");
    double timing=0;
    for(int length:{0,1,7,500,450000})for(int tick:{0,length/2,length})for(int denom:photo::speeds){
        auto exposure=photo::TimeRange::from(tick,length,denom);
        double lo=-1.;
        for(int i=0;i<192;++i){
            double t=exposure.at(i,192);
            verify(t>=lo&&t>=0.&&t<=length,"Shutter outside recording");
            lo=t;
        }
        timing=max(timing,abs((exposure.last-exposure.first)*spec::tick-
            (denom?min(1./denom,length*spec::tick):0.)));
    }
    verify(timing<1.e-11,"Shutter timing");
    // One fractional render of a moving assembly. The intermediate
    // geometry must remain separate from both integration endpoints.
    auto a=std::make_unique<Car>();
    auto& from=a->state;
    from.wheels[1].detached=1;
    auto& part=from.shell.impactFrame.parts[int(Panel::Hood)];
    part.moving=.002;part.pose.p={1.,2.,3.};
    auto b=std::make_unique<Car>(*a);
    auto& to=b->state;
    to.bridges.at[0].q=-.12;
    to.wheels[1].freePos={.1,.2,.3};
    to.shell.impactFrame.parts[int(Panel::Hood)].pose={{1.5,2.,4.},rz(.17)};
    to.shell.node[3].elastic=V{.04,.02,-.08};
    to.shell.impactFrame.moving=panelBit(Panel::Hood);
    auto before=a->hash(),after=b->hash();
    auto scratch=std::make_unique<Car>();
    photo::develop(*scratch,*a,*b,blend(sample(*a),sample(*b),.25),.25);
    auto& x=scratch->state;
    verify(norm(x.wheels[1].freePos-V{.025,.05,.075})<1.e-10&&
        norm(x.shell.impactFrame.parts[int(Panel::Hood)].pose.p-V{1.125,2.,3.25})<1.e-10&&
        abs(x.bridges.at[0].q+.03)<1.e-10&&abs(x.shell.node[3].elastic.z+.02)<1.e-10&&
        before==a->hash()&&after==b->hash(),"Subtick geometry leaked into a checkpoint");
    out<<"Checked "<<probes<<" projected points on five sensor shapes at four focal lengths and four distances. "
       <<"The largest shift of a focused point, excluding subpixel sampling, was "<<high
       <<" pixels. Maximum shutter duration error including boundary clamping was "<<timing<<" seconds.\n\n";
}
double delta(const Bitmap& a,const Bitmap& b){
    verify(a.width==b.width&&a.height==b.height,"Mismatched scenes");
    double sum=0.;
    for(size_t i=0;i<a.bytes.size();i+=4)
        for(int c=0;c<3;c++)sum+=abs(int(a.bytes[i+c])-int(b.bytes[i+c]));
    return sum/(3.*a.width*a.height);
}
void expectSize(const fs::path& file,int w,int h,bool gray){
    @autoreleasepool{
        auto bitmap=[NSBitmapImageRep imageRepWithData:[NSData dataWithContentsOfFile:[NSString stringWithUTF8String:file.c_str()]]];
        verify(bitmap&&bitmap.pixelsWide==w&&bitmap.pixelsHigh==h,"PNG size mismatch");
        if(gray){
            int varied=0;
            for(int y=15;y<h;y+=83)for(int x=5;x<w;x+=37){
                auto c=[bitmap colorAtX:x y:y];
                auto rgb=[c colorUsingColorSpace:NSColorSpace.sRGBColorSpace];
                verify(rgb&&abs(rgb.redComponent-rgb.greenComponent)<.008&&abs(rgb.blueComponent-rgb.greenComponent)<.008,
                       "Interface or colour leaked into monochrome photo");
                varied+=rgb.redComponent>.26;
            }
            verify(varied>10,"Empty print");
        }
    }
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/photo";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Photo mode\n\n";optics(out);
            if(w<=0)return 0;
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;auto& m=p.photo;
            int frames=0;
            auto capture=[&](std::string name=""){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(f.still)m.complete(p,render,f);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    ++frames;
                    return pixels;
                }
            };
            auto digest=[&](std::string label){
                p.tick(.08);p.tick(.07);
                verify(m.steady,"Preview did not settle");
                while(m.step<m.samples())capture();
                auto shot=capture(label);
                verify(!render.stats().triangles,"Cached photo rendered the 3D scene again");
                return shot;
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(what))+" id "+std::to_string(index));
            };
            auto save=[&](std::string name){
                for(int k=0;k<200&&m.printing&&!m.writing;++k)capture(k==3?name+"-progress":"");
                verify(m.writing&&m.printing,"Missing print job");
                for(int k=0;k<3000&&m.writing;++k){
                    p.tick(.004);
                    std::this_thread::sleep_for(std::chrono::milliseconds(4));
                }
                verify(!m.printing&&!m.writing&&fs::is_regular_file(m.saved),"Photo export failed");
                fs::copy_file(m.saved,dir/(name+".png"),fs::copy_options::overwrite_existing);
                return m.saved;
            };
            Gamepad pad;PadState input;pad.apply(p,input);
            auto pulse=[&]{pad.apply(p,input);input={};pad.apply(p,input);};
            auto press=[&](B k){input[k]=true;pulse();};
            p.tick(1./60.);p.tap(K::Photo);
            check(p.screen==S::Home&&!m.stage,"A drive is required");
            p.tap(K::Build);p.tap(K::Right);p.tap(K::Right);p.tap(K::Right);
            p.tap(K::Accept);
            verify(p.onLane()&&g.entryKmh==80,"Select Flight test");
            for(int i=0;i<4000&&g.passage.total.air<42;++i)p.step({.analog=true});
            check(g.passage.total.air==42,"Stop inside a real four-wheel jump");
            const auto stable=g.car.hash();const auto flags=g.flags;
            const auto setup=g.setup;
            const int tick=g.run.size();double drive=p.driveTime;
            p.tap(K::Photo);
            check(p.screen==S::Photo&&m.stage&&m.tick==tick&&m.length()==tick&&m.stage->car.hash()==stable,
                  "Open from a moving car at the latest solved tick");
            capture("first");
            auto frame=digest("camera");
            check(delta(frame,capture())<.01,"Unchanged preview reuses the developed pixels");
            auto revision=m.revision;
            p.mouse(m.image.x+12,m.image.y+21,1);p.drag(6.,4.,44.,32.);p.release();
            double a=m.setup.azimuth;
            p.mouse(m.image.x+8,m.image.y+23,2);p.drag(6.,4.,36.,27.);p.release();p.scroll(3.);
            check(m.revision>revision&&!m.steady&&m.setup.distance<9.10&&m.setup.pan!=0.&&a!=35.&&m.setup.azimuth==a,
                  "Drag, right drag and scroll control orbit, pan and distance");
            click(Click::Tab,1);capture();
            click(Click::Plus,1);click(Click::Minus,2);
            check(m.tab==1&&m.setup.iris==4&&m.setup.focus<0.,"Set aperture and focal plane by mouse");
            p.tap(K::Zero);p.tap(K::Reset);
            p.tap(K::Right);p.tap(K::Right);p.tap(K::Strip);
            auto tracked=digest("lens");
            check(m.setup.speed==5&&m.setup.track==1&&m.tab==1,"Tracking preset uses a 1/30 second shutter");
            m.setup.track=0;m.aim();
            auto locked=digest("tripod");
            auto difference=delta(tracked,locked);
            check(difference>.45,"A fixed camera and a following camera produce distinct motion trails");
            p.tap(K::Strip);p.tap(K::Right);p.tap(K::Right);p.tap(K::Right);
            capture("portrait");
            p.mouse(m.rail.x+.5*m.rail.w,m.rail.y+10,1);p.release();
            check(m.tick==int(round(.5*tick))&&g.run.size()==tick&&g.car.hash()==stable,"Scrub a private copy without branching the drive");
            p.tap(K::Strip);p.tap(K::Strip);capture("moments");
            using Event=photo::Moments;
            auto& at=m.moments.at;
            check(m.tab==int(photo::Tab::Moments)&&at[Event::Jump]==tick-41&&at[Event::Lift]==tick-21&&
                  at[Event::Landing]<0&&at[Event::Peak]<0&&at[Event::Load]>0,
                  "Mid-flight recording has lift and midair markers with no invented landing or strike");
            click(Click::Row,Event::Jump);auto point=m.tick;
            click(Click::Row,Event::Landing);
            check(point==tick-41&&point==m.tick,"An unavailable moment leaves the cursor in place");
            p.tap(K::Reset);capture();p.tap(K::Accept);capture();p.tap(K::Back);
            check(!m.printing&&p.screen==S::Photo&&!fs::exists(profile/"Screenshots"),"Cancel a print before the final pass");
            p.tap(K::Back);
            check(p.screen==S::Drive&&!m.stage&&g.car.hash()==stable&&g.setup==setup&&g.flags==flags&&g.run.size()==tick&&p.driveTime==drive,
                  "Time, settings, car, flags and input history survive a round trip");
            p.tap(K::Back);capture("pause");click(Click::KeyAction,int(K::Photo));
            check(p.screen==S::Photo&&m.source==S::Pause,"Pause button opens the camera");
            press(B::B);press(B::Right);press(B::RB);press(B::Down);press(B::Right);
            check(p.screen==S::Photo&&m.tab==1&&m.row==1&&m.setup.iris==4,"Controller enters from Pause and adjusts the lens");
            input.x=.91;input.y=.81;input.lookX=.76;input.lookY=-.83;input.power=.86;pulse();
            check(m.setup.pan>0.&&m.setup.height>0.&&m.setup.elevation<9.&&m.setup.azimuth<35.&&m.setup.distance<9.10,
                  "Both sticks and triggers are analog");
            press(B::Y);press(B::L3);press(B::L3);press(B::R3);
            check(m.tick==tick-1,"Stick clicks step backward and forward by 2 ms");
            press(B::X);capture("clean");press(B::X);
            m.setup.quality=0;m.setup.chroma=0;m.setup.ratio=0;m.aim();
            press(B::A);
            auto first=save("bw-4k");expectSize(first,3840,2160,true);
            check(g.car.hash()==stable&&g.run.size()==tick,"A 3840 × 2160 monochrome PNG contains no controls or guides");
            press(B::RB);press(B::RB);capture("output");press(B::B);
            verify(p.screen==S::Pause,"Leave via controller");
            p.tap(K::Replay);p.seek(tick-55);
            g.playing=true;auto frozen=g.shown().hash();
            auto pos=g.playHead;
            p.plot.open=false;
            capture("replay");press(B::Options);
            check(p.screen==S::Photo&&m.tick==pos,"Replay opens at its playhead");
            m.preset(2);m.setup.lens=104;m.setup.light=1;m.setup.speed=5;
            m.setup.ratio=4;m.setup.distance=30;m.setup.quality=0;m.setup.resolution=0;m.aim();
            capture("moving");p.tap(K::Shot);
            auto second=save("tall");expectSize(second,1080,1920,false);
            check(first!=second&&m.saved==second,"A second, portrait exposure has a unique filename");
            p.tap(K::Export);check(p.openScreenshots,"Reveal the screenshot directory");
            p.tap(K::Back);
            check(p.screen==S::Replay&&g.playHead==pos&&g.playing&&g.shown().hash()==frozen&&g.car.hash()==stable,
                  "Return to the same playing replay and the same live car");
            capture("returned");
            verify(render.stats().triangles>0,"Exit did not restore live rendering");
            p.tap(K::Back);p.gamepad=p.padGuide=false;
            auto run=[&](timing::Scene test,double seconds){
                test.stage(g);p.driveStart();
                for(int j=0;j<int(round(500.*seconds));j++)p.step(test.drive(g,j*spec::tick));
                auto hash=g.car.hash();
                p.tap(K::Photo);verify(m.stage&&p.screen==S::Photo&&m.tick==g.run.size(),"Second photo session");
                p.tap(K::PaintMinus);verify(m.tab==int(photo::Tab::Moments),"Time tab via LB");
                return hash;
            };
            auto test=run(timing::lanes[3],7.);
            check(m.moments.ready&&at[Event::Landing]>at[Event::Jump]&&at[Event::Lift]<at[Event::Landing]&&
                  m.moments.flight==92&&at[Event::Jump]==1175&&at[Event::Landing]==1267&&g.passage.total.air==180,
                  "Of 360 ms airborne across two jumps, the longest interval runs from tick 1175 to 1267 (184 ms)");
            m.row=Event::Landing;p.tap(K::Right);
            auto countWheels=[&](int t){
                auto loads=g.run.channels(t,telemetry::Load);
                return std::count_if(loads.begin(),loads.end(),[](float k){return k>.06f;});
            };
            check(countWheels(m.tick)>0&&!countWheels(m.tick-1)&&g.car.hash()==test,
                  "Touchdown selects the first loaded tire on the first solved landing tick");
            p.tap(K::PaintPlus);p.tap(K::Right);p.tap(K::Right);p.tap(K::Right);
            digest("axle");p.tap(K::Back);
            test=run(timing::tour[12],9.);
            out<<"\nPole contact at "<<at[Event::Hit]*spec::tick<<" s. Peak load "<<m.moments.impact
               <<" kN at "<<at[Event::Peak]*spec::tick<<" s.\n\n";
            check(at[Event::Hit]>0&&at[Event::Peak]>=at[Event::Hit]&&m.moments.impact>10.,
                  "A pole strike produces separate first and maximum body load markers");
            m.row=Event::Peak;p.tap(K::Right);capture("peak");
            p.tap(K::PaintPlus);p.tap(K::Left);
            check(m.group==6&&m.setup.patch>=0&&m.setup.subject==int(photo::Target::Hit)&&
                  norm(m.centre-worldPatch(m.stage->car.state.shell.impactFrame,m.setup.patch,m.stage->car.frame()))<1e-8,
                  "Contact preset follows the deformed patch on the struck panel");
            m.setup.speed=3;m.aim();digest("contact");
            int pressed=m.tick;
            m.seek(at[Event::Hit]-1);
            check(m.tick<pressed&&m.setup.patch>=0&&norm(m.setup.point(m.stage->car)-m.centre)<.00001&&g.car.hash()==test,
                  "The same material point can be inspected before contact");
            p.tap(K::Back);
            test=run(timing::tour[9],8.48);p.tap(K::PaintPlus);
            m.setup.speed=5;m.aim();digest("piano");
            check(g.car.hash()==test&&m.display&&m.low&&m.display->car.state.bridges.touched,
                  "Moving plates sample a private interpolated state");
            p.tap(K::Back);
            test=run(timing::tour[0],2.42);m.setup.speed=4;m.setup.light=3;m.aim();digest("water");
            check(g.car.hash()==test&&at[Event::Slide]>0&&m.moments.slide>.5,
                  "Loaded tire slip in standing water produces a searchable marker");
            p.tap(K::Back);
            test=run(timing::tour[4],3.45);p.tap(K::PaintPlus);
            m.setup.speed=4;m.aim();digest("pins");
            check(g.car.hash()==test&&m.display->car.state.markers.count>0,
                  "Loose bodies in an exposure survive return to the solved scene");
            p.tap(K::Back);
            fs::create_directory_symlink(profile/"Screenshots",profile/"link");
            auto refused=photo::PrintJob::save(Bitmap(10,10),profile/"link");
            refused->finish();
            check(refused->state.load()<0,"Refuse writes through a redirected output folder");
            for(auto& x:fs::directory_iterator(profile/"Screenshots"))
                verify(!x.path().filename().string().starts_with(".part"),"Partial PNG left behind");
            fs::remove_all(profile);
            out<<"\n"<<frames<<" graphics passes including cached views. Tripod versus tracking changed mean screen RGB by "
               <<difference<<" levels. The original drive stopped at tick "<<tick<<".\n";
            if(!out)throw std::runtime_error("Report unavailable");
            std::cout<<"Photo mode passed\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
