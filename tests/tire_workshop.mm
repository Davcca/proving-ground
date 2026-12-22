#include "gamepad.hpp"
#include "pilot.hpp"
#include "tirelab.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using W=Pilot::TireBench;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/tire-workshop";
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Tire workshop\n\n";
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;auto& e=p.experiment;auto& w=p.workshop;
            const auto& tires=g.setup.load.tires;
            Gamepad pad;PadState input;
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            int frames=0;
            auto capture=[&](std::string name,int width=1440,int height=810){
                auto hash=g.shown().hash();
                Frame f=p.frame(double(width)/height);
                p.present(render,width,height);
                render.capture(g,f,width,height).png(dir/(name+".png"));
                require(g.shown().hash()==hash,"Render changed state");++frames;
            };
            p.gamepad=true;pad.apply(p,input);
            p.launch(Mode::Free,Location::Bump,true);
            for(int i=0;i<320;i++)g.tick({});
            auto baseline=g.car.hash();
            press(B::Options);
            for(int i=0;i<3;i++)press(B::Up);
            require(p.tireRow()&&tires==TireSet{},"Tire row not reachable");
            capture("setup");
            press(B::X);
            require(w.open&&w.selected==W::BothAxles,"No tire workshop");
            capture("road");
            press(B::A);
            require(e.ready()&&e.sample&&e.source.fresh&&e.job->tireTest==0&&e.request.factor==variation::Fitment&&
                    e.request.value==2.&&e.sample->size()==rubber::trials[0].steps,"Ice climb comparison failed");
            const auto& a=e.job->original->run;const auto& b=e.job->experiment->run;
            require(a.size()==b.size(),"Different lengths");
            auto first=std::make_unique<Car>(),second=std::make_unique<Car>();
            a.seek(*first,a.size());b.seek(*second,b.size());
            double left=first->frame().p.x,right=second->frame().p.x;
            require(left>815&&left<841&&right>884,"Could not distinguish grip on ice");
            require(first->state.wheels[1].compound==Compound::Road&&second->state.wheels[1].compound==Compound::Studded,
                    "Unexpected fitted tires");
            out<<"The 20% ice climb applied identical accelerator inputs over "<<a.size()<<" ticks. Road ended at x = "
               <<left<<" m. Studded ended at x = "<<right<<" m.\n\n";
            auto read=std::make_unique<Recording>();
            auto reload=std::make_unique<Car>();
            require(b.save(dir/"winter.pgr")&&read->load(dir/"winter.pgr"),"Save fitted setup");
            read->seek(*reload,read->size());
            require(reload->hash()==second->hash()&&reload->spec==second->spec,"Changed studded setup on disk");
            capture("climb");
            press(B::A);
            require(e.watching()&&p.plot.group==telemetry::Grip&&e.split,"Paired playback");
            capture("pair");
            press(B::B);press(B::B);
            require(w.open&&p.tireRow()&&p.origin==Screen::Drive&&g.car.hash()==baseline&&g.run.size()==320,"Did not restore drive");
            press(B::Right);press(B::Right);
            require(tires==TireSet::all(Compound::Studded),"Matching tires");
            press(B::Down);press(B::Down);press(B::Right);
            require(tires==TireSet{Compound::Studded,Compound::Trail},"Separate rear compound");
            capture("axles",1120,840);
            capture("wide",1920,832);
            press(B::R3);
            require(!w.open&&p.testStand&&p.testStand->corner==2,"Inspect the selected axle");
            capture("trail");
            press(B::Up);capture("studs");
            press(B::Left);capture("winter");
            require(tires.front==Compound::Winter&&tires.rear==Compound::Trail,"Changed only the front pair");
            press(B::Left);capture("touring");
            press(B::Left);capture("track");
            // Same hub, light, angle and tread depth. Check the unlabelled
            // side views as well as exporting the tread and face comparison.
            constexpr int side=416,band=54,n=TireSet::count;
            Bitmap sheet(n*side,side*2+band);
            for(int i=0;i<n;++i){
                press(B::Right);
                require(int(tires.front)==i&&g.car.state.wheels[0].compound==tires.front,"Live tire mismatch");
                for(int row:{0,1}){
                    p.testStand->yaw=row?pg::pi/2:.63;p.testStand->pitch=row?.05:.24;
                    auto f=p.frame(1.);
                    f.hud=false;f.camera.shift=0;
                    auto tile=render.capture(g,f,side,side);
                    for(int y=0;y<side;y++)
                        std::copy_n(tile.bytes.data()+4*y*side,4*side,
                            sheet.bytes.data()+4*((band+row*side+y)*sheet.width+i*side));
                }
            }
            int least=255;
            for(int i=0;i<n;i++)for(int j=0;j<i;j++){
                long sum=0;
                for(int y=side/4;y<3*side/4;y++)for(int x=side/4;x<3*side/4;x++){
                    auto k=4*((band+side+y)*sheet.width+x);
                    for(int ch=0;ch<3;ch++)sum+=abs(sheet.bytes[k+4*i*side+ch]-sheet.bytes[k+4*j*side+ch]);
                }
                least=min(least,int(sum/(3*side*side/4)));
            }
            require(least>7,"Two tire sets have indistinguishable wheel faces");
            out<<"Smallest mean RGB channel difference over ten pairs of wheel faces was "<<least<<" / 255.\n\n";
            sheet.draw([&]{
                [[NSColor colorWithSRGBRed:.055 green:.077 blue:.09 alpha:1.] setFill];
                NSRectFill(NSMakeRect(0,0,sheet.width,band));
                auto style=@{NSFontAttributeName:[NSFont systemFontOfSize:23 weight:NSFontWeightSemibold],
                             NSForegroundColorAttributeName:NSColor.whiteColor};
                for(int i=0;i<n;i++){
                    auto name=[NSString stringWithUTF8String:rubber::name(Compound(i))];
                    auto size=[name sizeWithAttributes:style];
                    [name drawAtPoint:NSMakePoint((i+.5)*side-size.width*.5,(band-size.height)*.5) withAttributes:style];
                }
            },false);
            sheet.png(dir/"wheel-sets.png");
            press(B::Y);
            for(int i=0;i<3;i++)press(B::Right);
            require(g.car.state.wheels[1].compound==Compound::Studded&&g.car.state.wheels[3].compound==Compound::Trail,
                    "Both axle changes reach the car while the inspector is open");
            baseline=g.car.hash();
            press(B::A);
            p.dt=1./60.;
            auto spin=p.frame(16./9.).interpolated->spin[0];
            require(spin!=p.frame(16./9.).interpolated->spin[0]&&g.car.hash()==baseline,"Tire rotation");
            press(B::A);press(B::Down);press(B::Right);press(B::Left);
            press(B::B);
            require(!p.testStand&&w.open&&w.selected==W::RearPair&&tires==TireSet{Compound::Studded,Compound::Trail},
                    "Return to workshop");
            press(B::Down);
            for(int i=0;i<11;++i)press(B::Left);
            press(B::Down);press(B::Left);
            press(B::Down);for(int i=0;i<5;++i)press(B::Left);
            press(B::Down);press(B::Right);
            require(w.trial==1&&g.setup.load.tenths()==16&&g.setup.coldKPa==285&&g.setup.road.air==-5,"Setup inputs");
            capture("edges",960,540);
            press(B::R3);
            capture("worn");
            press(B::RB);
            require(g.setup.load.tenths()==21,"Restore half a millimetre");
            press(B::LB);press(B::B);
            require(w.open&&w.trial==1&&g.setup.load.tenths()==16,"Retain trial");
            w.selected=W::Trial;
            press(B::A);
            require(e.ready()&&e.tab==4&&e.job->tireTest==1&&e.request.value==0.&&e.source.original(variation::Fitment)==tires.index()&&
                    e.job->result.a.stop>5&&e.job->result.b.stop>5,"Mixed set not replayable");
            out<<"The second test used 1.6 mm studs in front and 1.6 mm Trail tires behind at −5 °C and 285 kPa. "
               <<"Freezing fog braking after a 40 km/h rolling start took "<<e.job->result.a.stop<<" m compared with "
               <<e.job->result.b.stop<<" m on four worn Road tires.\n\n";
            capture("stop");
            press(B::B);press(B::B);press(B::B);
            require(!w.open&&p.screen==Screen::Drive&&g.car.spec.load.tires==tires&&g.car.spec.coldKPa==285&&
                    g.car.spec.load.tenths()==16&&g.car.spec.road.air==-5&&g.run.size()==320&&g.run.verify()==-1,
                    "Workshop applies to this drive and keeps its recording");
            auto chassis=g.car.frame();
            for(int sign:{-1,1}){
                Frame f;f.hud=false;f.paint=0xd4e1e9;
                f.camera={chassis*V{3.9,sign*7.7,1.29},chassis*V{1.4,0.,.70},Z,23.};
                f.camera.view=5;
                render.capture(g,f,1440,810).png(dir/(sign>0?"mixed-left.png":"mixed-right.png"));
            }
            auto saved=std::make_unique<Pilot>(profile);
            require(saved->game.setup.load.tires==tires&&saved->game.setup.coldKPa==285&&
                    saved->game.car.spec.load.tires==tires,"Garage did not restore fitted tires");
            auto file=profile/"driver.cfg";
            std::ifstream in(file);std::string prefs((std::istreambuf_iterator<char>(in)),{});
            auto tail=prefs.find("tires ");
            require(tail!=std::string::npos,"Tire preference record missing");
            for(auto suffix:{"","tires -1 4\n","tires 5 1\n","tires 256 0\n","tires 1\n","tires 4 222222222222\n"}){
                std::ofstream(file)<<prefs.substr(0,tail)<<suffix;
                auto check=std::make_unique<Pilot>(profile);
                require(check->game.setup.load.tires==TireSet{}&&check->game.setup.coldKPa==285,"Invalid setup changed another preference");
            }
            p.savePreferences();
            p.tap(K::Options);for(int i=0;i<3;i++)p.tap(K::Up);p.tap(K::Space);
            require(w.open,"Keyboard entry");
            p.tap(K::Reset);
            require(tires==TireSet{}&&g.setup.coldKPa==290.&&!g.setup.load.worn&&g.setup.road.air==-5&&
                    g.car.spec.load.tires==tires&&!g.car.spec.load.worn&&g.car.spec.coldKPa==290.,"Fresh set");
            p.tap(K::PaintPlus);
            require(w.trial==2,"Shoulder button route");
            p.tap(K::Space);
            require(!w.open&&p.screen==Screen::Drive&&g.loc==Location::Straight&&g.car.spec.road.weather==Weather::Snow&&
                    g.setup.road.weather==Weather::Clear&&g.run.size()==0,"Temporary weather escaped trial");
            // Switch to the rolling failure drill from a live drive.
            // The test and comparison do not replace that drive.
            for(int i=0;i<1950;++i)g.tick({});
            auto intact=g.car.hash();
            p.tap(K::Options);for(int i=0;i<3;i++)p.tap(K::Up);p.tap(K::Space);
            for(int i=0;i<4;i++)p.tap(K::PaintPlus);
            require(w.open&&w.trial==rubber::lockup,"Lockup drill");
            capture("lockup");
            press(B::A);
            require(e.ready()&&e.job->tireTest==rubber::lockup&&e.request.factor==variation::ABS&&e.request.value==0.&&
                    e.kind(e.tab)==13&&e.job->result.a.flat<.000005&&e.job->result.b.flat>.00002,"Lockup study");
            out<<"Braking from 155 km/h left a flat of "<<e.job->result.a.flat*1000<<" mm with ABS, and "
               <<e.job->result.b.flat*1000<<" mm with ABS off.\n\n";
            capture("lock-result");
            press(B::A);
            require(e.watching()&&p.plot.open&&p.plot.group==telemetry::FlatSpots&&p.plot.solo>=0&&p.plot.solo<4&&
                    g.playHead==e.job->result.focus.tick&&p.frame(1.6).flatView,"Paired tread wear");
            capture("cut");p.seek(3750);capture("spin");
            capture("cut-small",960,540);capture("cut-wide",2048,864);capture("cut-tall",1200,900);
            press(B::B);press(B::B);
            require(w.open&&g.car.hash()==intact,"Brake comparison changed active drive");
            p.tap(K::PaintPlus);
            require(w.open&&w.trial==rubber::frontLeak,"Missing front leak test");
            capture("leak");
            p.tap(K::Accept);
            require(e.ready()&&e.source.event==Game::faultAt&&e.request.factor==variation::Puncture&&
                    e.request.value==2.&&e.kind(e.tab)==13&&e.job->result.focus.group==telemetry::Inflation&&
                    e.job->result.b.endKPa[1]<5,"Workshop fault report");
            capture("rapid");
            p.tap(K::Accept);
            require(e.watching()&&p.plot.open&&p.plot.group==telemetry::Inflation&&p.plot.solo==1&&
                    g.playHead==Game::faultAt&&g.shown().state.wheels[1].tire.leak==0.,"Paired playback cursor");
            capture("pair-fault");
            p.seek(1320);capture("deflating");
            capture("compact-fault",960,540);
            capture("tall-fault",1200,900);
            capture("wide-fault",2048,864);
            require(p.plot.peakValue<1.&&p.plot.peak>1320,"Pressure minimum cursor");
            auto low=p.plot.peak;
            press(B::R3);
            require(g.playHead==low&&g.shown().state.wheels[1].tire.kPa<1.,"R3 did not seek to lowest pressure");
            p.seek(1950);capture("flat");
            require(g.shown().state.wheels[1].tire.kPa<5&&e.job->original->shown().state.wheels[1].tire.kPa>250,
                    "Unexpected paired pressures");
            p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);p.tap(K::Back);
            require(g.car.hash()==intact&&p.screen==Screen::Drive,"Pressure test changed current drive");
            p.tap(K::Replay);g.playing=false;p.seek(259);
            const auto pose=g.shown().hash();
            p.tap(K::W);e.select(variation::Puncture);
            for(int i=0;i<4;++i)p.tap(K::Right);
            require(e.request.factor==variation::Puncture&&e.request.value==6.&&e.source.event==259,"Replay rate or timing");
            capture("timing");
            p.tap(K::Accept);
            if(e.running()){e.job->finished.wait();e.update(p);}
            require(e.ready()&&e.job->result.modified!=intact&&e.job->result.b.peakSkin>=-5.&&
                    e.job->experiment->run.applied(259).flags&Controls::failure(6),"Slow leak replay");
            p.tap(K::Accept);p.seek(1800);capture("slow");
            p.tap(K::Back);p.tap(K::Back);
            require(p.screen==Screen::Replay&&g.car.hash()==intact&&g.playHead==259&&g.shown().hash()==pose,"Returned to wrong tick");
            p.tap(K::Back);
            p.tap(K::Options);for(int i=0;i<3;i++)p.tap(K::Up);p.tap(K::Space);p.tap(K::PaintPlus);
            require(w.trial==rubber::rearLeak,"Rear right live drill");
            p.tap(K::Space);
            require(!w.open&&p.screen==Screen::Drive&&g.tireFault==4&&g.loc==Location::Straight,"No live tire drill");
            for(int i=0;i<1650;i++)p.step({});
            require(g.car.state.wheels[3].tire.leak>0.&&g.car.state.wheels[3].tire.kPa<5,"No rear tire leak");
            capture("drill");
            p.tap(K::Inspect);p.tap(K::Reset);p.tap(K::Left);p.tap(K::Four);
            require(p.corner==3&&p.tires.page==tires::Page::Heat,"Heat page selection");
            capture("rim");
            out<<"Pressure loss began on input 750 in the workshop. An independent comparison on a snow drive used "
                  "a slower leak on input 259 and restored the exact cursor. A new drive lost its right rear tire pressure.\n\n";
            out<<frames<<" captures. Controller, keyboard, replay, setup restoration and old profiles passed.\n\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
