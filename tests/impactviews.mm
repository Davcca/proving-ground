#include "renderer.hpp"
#include "launch.hpp"
#include "panelview.hpp"
#include <iostream>
using namespace pg;
using namespace pg::art;
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/struct";
        fs::create_directories(dir);
        int width=argc>2?atoi(argv[2]):1200;std::string range=argc>3?argv[3]:"012345";
        try{
            Renderer render(MTLCreateSystemDefaultDevice(),argc>4?argv[4]:"client/road.metal");
            auto game=std::make_unique<Game>();auto& g=*game;g.restart(Mode::Free,Location::Pole);
            Frame frame;frame.hud=false;frame.garage=true;
            Bitmap dash(600,370);drawDisplay(dash,g);render.dash(dash);
            auto view=[&](std::string name,V eye,V target,double fov=35,int type=3){
                @autoreleasepool{
                    auto pose=g.car.frame();
                    g.gear=g.car.state.inputs.gear;
                    drawDisplay(dash,g);render.dash(dash);
                    frame.now=g.car.state.clock;
                    frame.camera={pose*eye,pose*target,pose.r.c,fov};
                    frame.camera.view=type;frame.mirror=false;
                    auto b=render.capture(g,frame,width,int(width*9/16));
                    b.png(dir/(name+".png"));
                    auto perf=render.stats();
                    std::cerr<<name<<"  "<<perf.gpu<<" ms GPU, "<<perf.frame<<" ms total\n";
                }
            };
            for(char letter:range){
                if(letter=='d'){
                    std::array<Launch,14> tests={Launch{ImpactCase::Wall,50},Launch{ImpactCase::Corner,50},
                        Launch{ImpactCase::Rear,50},Launch{ImpactCase::Wall,90},
                        Launch{ImpactCase::HeadOn,50},Launch{ImpactCase::HeadOn,68,.55},
                        Launch{ImpactCase::HeadOn,78,.9},Launch::measured(Study::DriverOffset),
                        Launch::measured(Study::Wall),Launch{ImpactCase::Side,78,-1.7},
                        Launch::catchDoor(Panel::LeftFront,32),Launch::catchDoor(Panel::RightFront,24),
                        Launch::catchDoor(Panel::LeftRear,55),Launch::catchDoor(Panel::RightRear,32)};
                    for(int i=0;i<int(tests.size());i++){
                        if(const char* select=getenv("PICK");select&&!strchr(select,"0123456789ABCD"[i]))continue;
                        auto t=tests[i];
                        t.position(g.car);frame={};frame.hud=false;frame.garage=true;
                        frame.paint=i%3==0?0xab1a24:i%3==1?0x223d73:0xc2c9d4;
                        bool rear=i==2||i==9;
                        for(int ms:{0,94,120,176,240,336,500,680,940,1400,2000}){
                            if(ms<176&&!isDoor(t.ajar))continue;
                            auto& car=g.car;
                            while(car.state.clock+.0001<ms*.001)car.step(Launch::neutral);
                            std::string id="case"+std::to_string(i)+"-"+std::to_string(ms);
                            double s=rear?-1.:1.;
                            V aim{1.38+1.23*s,0.,.612};
                            if(isDoor(t.ajar)){
                                aim=car.frame().local(car.state.shell.impactFrame.parts[int(t.ajar)].pose.p);
                                frame.barrier=ms<350?t.fixture():-1;
                                view(id,aim+V{1.25,3.25*t.hand(),1.37},aim,34);
                            }else view(id,aim+V{2.746*s,3.55,1.31},aim,32);
                            auto mesh=render.surface();auto& f=car.state.shell.impactFrame;
                            double low[panelCount],gap[panelCount];V lowAt[panelCount]{};
                            std::fill_n(low,panelCount,100.);std::fill_n(gap,panelCount,100.);
                            for(auto& q:mesh.samples){
                                int k=(q.code>>11)&31;
                                if(!f.moves(Panel(k))||q.cut< -1.55)continue;
                                V p=car.frame()*(V(q.at)+V(q.shift));
                                if(p.z<low[k]){lowAt[k]=q.at;low[k]=p.z;}
                                gap[k]=min(gap[k],nearestPoint(p,site().objects[t.fixture()]).gap);
                            }
                            for(int k=1;k<panelCount;k++)if(f.moves(Panel(k))){
                                auto& u=f.parts[k];auto p=car.frame().local(u.pose.p);
                                fprintf(stderr,"part %d %d %d %u %d gap %.1f floor %.1f centre %.2f %.2f %.2f low %.2f %.2f %.2f\n",
                                    i,ms,k,u.pinned,bool(u.settled),gap[k]*1e3,low[k]*1e3,p.x,p.y,p.z,lowAt[k].x,lowAt[k].y,lowAt[k].z);
                            }
                            if(ms==1400){
                                auto focus=aim;
                                for(int j=1;j<panelCount;j++)if(f.parts[j].free){
                                    focus=car.frame().local(f.parts[j].pose.p);
                                    view(id+"-part"+std::to_string(j),focus+V{1.364*s,1.225,1.421},focus,52);
                                }
                                view(id+"-full",aim+V{4.65*s,5.55,3.61},aim,40.);
                            }
                        }
                    }
                    continue;
                }
                if(letter=='v'){
                    g.restart(Mode::Free,Location::Pits);frame={};
                    frame.hud=false;frame.garage=true;frame.paint=0x8e111d;
                    frame.exploded=true;frame.offsets=spreadParts(1.);
                    view("expanded",{6.41,7.843,5.015},{1.35,0,.787},29);
                    view("plan",{1.387,.184,9.703},{1.38,0,.81},38);
                    view("rearward",{-4.04,-6.59,3.8},{1.38,0.,.69},32);
                    view("opened",{1.280,1.812,1.151},{1.38,.483,.649},61);
                    view("right",{1.45,-1.69,1.269},{1.43,-.56,.642},63);
                    view("edge",{.66,1.64,.976},{1.53,2.,.646},52);
                    view("stern",{-2.041,.19,1.43},{-.397,0.,.67},52);
                    view("rear-structure",{-1.934,.264,.482},{-.615,0.,.49},46);
                    view("rear-corner",{-1.04,1.09,.696},{-.598,.548,.515},45);
                    view("lampback",{3.664,.734,1.315},{4.363,1.237,1.028},30);
                    view("tail-lamp",{-.947,.887,1.477},{-1.397,1.274,1.261},34);
                    view("lip",{4.655,-.16,1.046},{3.47,0,.653},55);
                    view("rear-inner",{-.629,.246,1.06},{-2.331,0,.561},49);
                    view("upper",{1.516,1.813,.971},{1.48,.778,1.04},76);
                    view("sky",{2.387,.69,3.693},{2.134,0.,.654},55);
                    frame={};frame.hud=false;frame.garage=true;
                    continue;
                }
                if(letter=='c'){
                    frame.garage=true;frame.paint=0x8e111d;
                    for(int i:{0,1,2,3}){
                        g.restart(Mode::Free,Location::Pits);
                        if(i){
                            Launch drop;drop.kind=ImpactCase(i);drop.kmh=drop.reference();drop.position(g.car);
                            for(int k=0;k<256;++k)g.car.step(Launch::neutral);
                        }
                        std::string id="bay"+std::to_string(i);
                        frame.strip=1;
                        view(id+"-bare",{4.834,1.56,2.1},{2.85,0,.644},31);
                        frame.strip=2;frame.service=true;
                        view(id+"-open",{4.834,1.56,2.1},{2.85,0,.644},31);
                        frame.strip=3;
                        view(id+"-nose",{5.389,.381,1.250},{2.901,.03,.533},32);
                        view(id+"-gear",{4.834,1.56,2.1},{2.85,0,.644},31);
                        view(id+"-pack",{4.689,-.456,.792},{3.242,0,.406},27);
                        view(id+"-tray",{3.247,-.197,2.4},{3.147,0,.413},28);
                        frame.undamaged=true;
                        view(id+"-before",{5.389,.381,1.250},{2.901,.03,.533},32);
                        frame.undamaged=false;frame.strip=4;
                        view(id+"-beam",{5.213,.385,.864},{3.242,0,.406},29);
                        frame.strip=5;
                        view(id+"-cassette",{4.689,-.456,.792},{3.242,0,.406},27);
                        frame.strip=0;frame.service=false;frame.undamaged=false;
                    }
                    continue;
                }
                if(letter=='b'){
                    g.restart(Mode::Free,Location::Pits);frame.paint=0x8e111d;frame.garage=true;
                    frame.bonnet=1.18;
                    view("bonnet",{5.3,1.31,1.86},{3.,0,1.034},32);
                    view("lid",{4.4,.15,.87},{2.92,0,1.44},43);
                    view("cargo",{4.2,-.12,2.38},{3.145,0,.661},34);
                    view("hinge",{3.62,1.25,1.455},{2.624,.57,.829},27);
                    frame.service=true;
                    view("carrier",{4.2,-.12,2.38},{3.145,0,.661},34);
                    view("gear",{4.9,-1.182,1.65},{2.946,0,.735},31);
                    frame.service=false;frame.bonnet=0;
                    continue;
                }
                if(letter=='f'){
                    g.restart(Mode::Free,Location::Pits);frame.paint=0x8e111d;frame.garage=true;
                    auto light=[&](uint32_t button,int gear){
                        g.flags|=button;g.gear=gear;for(int k=0;k<8;++k)g.tick({});
                    };
                    light(0,1);
                    view("brake",{-3.52,1.743,1.138},{-.511,.256,.752},29);
                    light(Controls::LeftTurn,-1);
                    view("backing",{-3.52,1.743,1.138},{-.511,.256,.752},29);
                    view("signal",{6.19,.762,1.159},{2.982,.023,.541},29);
                    view("signal-detail",{4.343,1.723,1.005},{3.278,.658,.678},22);
                    light(Controls::Hazards,1);
                    view("hazards",{6.19,.762,1.159},{2.982,.023,.541},29);
                    view("hazards-rear",{-3.52,1.743,1.138},{-.511,.256,.752},29);
                    continue;
                }
                bool sweep=letter=='p'||letter=='q';
                int test=sweep?6:letter-'0';if(test<0||test>9)continue;
                Launch drop;drop.kind=test==6?ImpactCase::HeadOn:test==7?ImpactCase::Wall:test==8?ImpactCase::Side:test==9?ImpactCase::Corner:ImpactCase(test);
                drop.kmh=test==6?72:test==7?88:test==8?43:drop.reference();
                if(test==9)drop.offset=.6;
                if(sweep){drop.kmh=68;drop.offset=letter=='p'?-.55:.55;}
                drop.position(g.car);
                int ticks=0;
                auto to=[&](double t){while(ticks*spec::tick<t){g.car.step(Launch::neutral);++ticks;}};
                std::string prefix=std::array{"side","post","wall","offset","rear","passenger","hard","high","sidefast","mirror"}[test];
                frame.paint=test==3?0x283c62:test==6?0xd4e1e9:0xb7101e;frame.garage=true;
                if(sweep){
                    double y=letter=='p'?-1.:1.;
                    std::string side(1,letter);
                    to(.19);frame.garage=false;
                    view(side+"-at",{3.87,4.52*y,2.4},{1.31,.1*y,.744},26);
                    frame.garage=true;
                    view(side+"-high",{4.141,2.147*y,2.58},{2.54,.352*y,.61},33);
                    view(side+"-near",{4.23,1.204*y,1.331},{2.561,.417*y,.752},29);
                    view(side+"-side",{2.55,3.126*y,1.237},{2.43,.414*y,.616},31);
                    to(.512);
                    view(side+"-after",{4.877,2.12*y,1.52},{2.394,.25*y,.617},30);
                    view(side+"-top",{3.081,1.02*y,3.47},{2.37,0,.543},46);
                }else if(test==9){
                    to(.176);view("mirror-ready",{.31,2.44,1.56},{2.134,.69,.938},29);
                    to(.235);view("mirror-air",{.17,2.74,1.21},{1.548,.635,.929},31);
                    to(.351);view("mirror-corner",{-.91,4.644,1.63},{.842,.433,.731},27);
                    to(1.40);auto h=g.car.state.shell.impactFrame.housings[0];
                    if(!h.released||h.rest<.23)throw std::runtime_error("Released housing did not settle");
                    V p=g.car.frame().local(h.frame.p);
                    frame.garage=false;view("mirror-ground",p+V{-.524,.581,.271},p,31);
                    continue;
                }else if(drop.side()){
                    double side=drop.hand();to(.137);
                    frame.garage=false;view(prefix+"-contact",{3.87,side*4.52,2.4},{1.31,side*.1,.744},26);
                    frame.garage=true;to(.52);
                    if(test==0){
                        view("seated",{1.285,.375,1.125},{3.48,.357,.8},63,1);
                        view("window",{1.285,.375,1.125},{1.67,.795,1.029},72,1);
                    }
                    view(prefix,{4.944,side*4.961,2.006},{1.58,side*.055,.692},27);
                    view(prefix+"-detail",{2.704,side*3.35,1.575},{1.37,side*.728,.771},29);
                    view(prefix+"-profile",{1.49,side*6.11,1.191},{1.39,side*.124,.721},26.2);
                    view(prefix+"-top",{3.31,side*2.88,5.095},{1.391,side*.056,.594},32);
                    view(prefix+"-rear",{-.68,side*3.68,1.437},{1.538,side*.63,.669},28);
                }else if(test==4){
                    to(.55);view(prefix,{-4.03,-4.19,1.562},{1.17,0,.698},25.1);
                    view(prefix+"-detail",{-3.12,1.25,1.125},{-.526,0,.6},31);
                }else{
                    to(.155);
                    frame.garage=false;view(prefix+"-contact",{3.256,5.21,1.305},{1.841,0,.647},29);
                    frame.garage=true;to(.513);
                    view(prefix,{6.035,4.145,1.755},{1.647,0,.713},27);
                    view(prefix+"-high",{4.937,2.073,3.376},{2.781,.08,.56},32);
                    view(prefix+"-detail",{5.42,1.862,1.174},{2.834,.203,.545},29);
                    view(prefix+"-profile",{2.41,5.944,1.036},{1.393,0,.703},26.3);
                    view(prefix+"-front",{6.636,.017,1.303},{1.676,0,.694},25);
                }
            }
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
