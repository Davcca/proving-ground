#include "renderer.hpp"
#include <iostream>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/views";
        bool quick=argc>2&&std::string(argv[2])=="quick";
        fs::create_directories(dir);
        try{
            Renderer render(MTLCreateSystemDefaultDevice(),argc>3?argv[3]:"client/road.metal");
            Game g;g.restart(Mode::Free,Location::Loop);
            Frame frame;frame.hud=false;
            Bitmap dash(600,370);drawDisplay(dash,g);render.dash(dash);
            auto view=[&](std::string filename,V eye,V target,double fov=35,int type=0){
                @autoreleasepool{
                    auto pose=g.car.frame();
                    frame.camera={pose*eye,pose*target,Z,fov};
                    frame.camera.view=type;frame.mirror=type==1;
                    auto b=render.capture(g,frame,quick?1280:1920,quick?720:1080);
                    b.png(dir/(filename+".png"));
                    auto perf=render.stats();
                    std::cerr<<filename<<" GPU "<<perf.gpu<<" ms / submit+GPU "<<perf.frame<<" ms / "<<perf.draws<<" draws "<<perf.triangles/1000<<"k tris\n";
                }
            };
            view("front",{6.18,3.54,1.53},{1.63,.02,.707},29.5);
            view("rear",{-3.478,-3.69,1.57},{1.239,-.062,.653},28.7);
            view("side",{1.49,8.48,1.079},{1.38,0,.701},20.2);
            view("chase",{-5.656,0,2.38},{3.99,0,.784},51);
            view("inside",eye,{6.38,.36,.33},61,1);
            view("hood",{2.43,.20,1.098},{10,0,.581},54,2);
            view("tail",{-5.36,0,1.06},{1.22,0,.75},26);
            view("nose",{7.44,0,1.13},{1.37,0,.70},27);
            view("rim",{3.045,2.38,.486},{2.875,.82,.345},32);
            view("lamp",{4.129,1.58,.905},{3.423,.673,.669},24);
            view("badge",{-.998,-.492,.968},{-.78,-.356,.85},52);
            frame.garage=true;
            view("studio",{6.41,4.633,1.66},{1.59,0,.72},26.2,3);
            view("back",{-4.03,-4.19,1.562},{1.17,0,.698},25.1,3);
            view("cab",{.853,0,1.197},{2.5,0,.849},50,1);
            frame.garage=false;
            if(!quick){
                g.restart(Mode::Free,Location::Pits);
                frame.paint=0xb2c2d0;
                view("pits",{5.7,-4.75,1.74},{1.36,0,.62},28);
                g.restart(Mode::Free,Location::Hill);view("ramp",{-5.45,0,2.45},{4,0,.847},54);
                g.restart(Mode::Free,Location::Pad);view("skidpad",{-5.45,0,2.45},{4,0,.847},54);
                g.restart(Mode::Free,Location::Curb,true);
                for(int k=0;k<2670;k++)g.advance({0,0,0,0,0});
                view("curb",{-.67,2.56,.74},{2.18,.5,.5},44);
                g.restart(Mode::Free,Location::Wall,true);
                for(int k=0;k<4550;k++)g.advance({0,0,0,0,0});
                view("damage",{2.39,5.25,1.74},{1.2,0,.6},33);
            }
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
