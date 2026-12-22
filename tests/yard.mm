#include "pilot.hpp"
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/yard";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Test area selection\n\n";
            std::unique_ptr<Renderer> render;
            int width=argc>2?atoi(argv[2]):0,height=argc>3?atoi(argv[3]):810;
            if(width)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>();auto& p=*ptr;auto& g=p.game;
            auto check=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<'\n';
            };
            auto image=[&](const std::string& name,Camera camera={}){
                if(!render)return;
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(width)/height);
                    if(norm(camera.position)>90){f.camera=camera;f.hud=f.mirror=false;}
                    p.present(*render,width,height);
                    render->capture(g,f,width,height).png(dir/(name+".png"));
                    if(hash!=g.shown().hash())throw std::runtime_error("Drawing altered the physical state");
                }
            };
            p.tick(1./60.);image("home");
            p.tap(Key::Three);
            check(p.screen==Screen::Stations&&p.station==quarryFirst,"3 opens the compact site on asphalt");
            image("quarry");
            p.tap(Key::Telemetry);
            check(p.station==apronFirst,"Tab reaches the Apron");
            p.tap(Key::Telemetry);
            check(p.station==loopFirst,"A second Tab opens High Loop");
            p.tap(Key::Telemetry);
            check(p.station==worksFirst,"A third Tab opens the Works");
            p.tap(Key::Telemetry);
            check(p.building(),"A fourth Tab opens the lane editor");
            p.tap(Key::Telemetry);
            check(p.passMenu(),"A fifth Tab opens North Pass");
            p.tap(Key::Telemetry);
            check(p.station==0,"A sixth Tab restores the large site");
            image("grounds");
            p.tap(Key::Telemetry);
            for(int i=0;i<9;i++)p.tap(Key::Down);
            check(p.station==stationIndex(Location::Articulation),"Reach the cross-axle exercise by keyboard");
            image("crawl-menu");
            p.tap(Key::PaintMinus);p.tap(Key::PaintPlus);
            check(p.station==stationIndex(Location::Articulation),"Changing areas remembers the previous selection");
            p.tap(Key::Space);p.tap(Key::Accept);
            check(p.screen==Screen::Drive&&g.flying&&g.loc==Location::Articulation,"Start rolling on the diagonal axle test");
            p.tap(Key::Telemetry);
            check(p.diagnostics==4,"The first telemetry page shows contact on the rough lanes");
            image("field");
            p.tap(Key::Telemetry);
            check(p.diagnostics==5,"The next page splits each wheel into its three contact bands");
            for(int i=0;i<4;i++)p.tap(Key::Telemetry);
            check(!p.diagnostics,"Cycle all five telemetry pages");
            p.tap(Key::Map);p.tap(Key::Back);
            check(p.screen==Screen::Drive&&g.loc==Location::Articulation,"Closing the map preserves the run");
            p.enter(Screen::Home);
            p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            sample();press(PadKey::Y);
            check(p.screen==Screen::Stations&&p.station>=quarryFirst,"Y opens the Quarry from the home screen");
            press(PadKey::LB);
            check(p.station<quarryFirst,"LB switches to the main site");
            press(PadKey::RB);
            check(p.station>=quarryFirst,"RB returns to the Quarry");
            image("pad-map");
            press(PadKey::A);
            check(p.screen==Screen::Drive&&course::compact(g.loc),"A launches a Quarry drive");
            p.gamepad=p.usingPad=false;
            if(render){
                for(auto& row:stations){
                    if(row.loc<Location::Elk)continue;
                    p.launch(Mode::Free,row.loc,false);p.tick(1./60.);
                    image("start-"+std::to_string(int(row.loc)));
                }
                p.launch(Mode::Free,Location::DryGrade,false);
                image("ridge",{{700,189,78},{861,266,3},Z,50});
                image("overview",{{677,67,252},{858,195,0},Z,58});
                image("approach",{{731,265,8},{820,275,2},Z,44});
                p.launch(Mode::Free,Location::Basin,false);
                image("basin",{{725,142,55},{788,92,0},Z,55});
                p.launch(Mode::Free,Location::Gap,false);
                image("gap",{{709,860,28},{782,918,0},Z,39});
                p.launch(Mode::Free,Location::Dock,false);
                image("port",{{1579,209,40},{1699,165,1},Z,41});
                p.launch(Mode::Free,Location::Garden,true);
                for(int i=0;i<5300;i++)g.advance({0.,sat(.115+.30*(4.-g.car.speed())),0,0,1,Controls::Raw});
                p.resetFrame();image("stone");
                V q=g.car.frame().p;
                image("stone-near",{q+V{7.5,-4.4,1.53},q+V{1.36,0.,.61},Z,43});
                p.launch(Mode::Free,Location::Articulation,true);
                for(int i=0;i<6900;i++){
                    g.advance({0.,sat(.115+.30*(3.3-g.car.speed())),0,0,1,Controls::Raw});
                    int wheels=0;for(auto& tire:g.car.state.wheels)wheels+=tire.load<1.;
                    if(wheels>=2){
                        p.resetFrame();q=g.car.frame().p;p.diagnostics=4;image("lift");p.diagnostics=0;
                        image("articulation",{q+V{3.9,-6.2,1.66},q+V{1.42,0,.32},Z,34});break;
                    }
                }
            }
            std::cout<<"Course selection passed\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
