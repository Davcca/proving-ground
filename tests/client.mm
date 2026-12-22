#include "pilot.hpp"
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/ui";
        int width=argc>2?atoi(argv[2]):1280,height=argc>3?atoi(argv[3]):720;
        fs::create_directories(dir);
        fs::path testdata=dir/"client-state";
        fs::create_directories(testdata);
        for(auto f:{"last.pgr","driver.cfg","best-2.pgg"})fs::remove(testdata/f);
        fs::remove(testdata/("last-"+std::to_string(spec::version)+".pgr"));
        fs::remove(testdata/("best-"+std::to_string(spec::version)+"-2.pgg"));
        try{
            {
                std::ofstream out(testdata/"driver.cfg");
                out<<"pg2 3 2 58 0 1 1 1 0 1\n.075 1 .025 .93 .98 -.95 .03 .91 1 5\n270 .65 22 75 0 23 0\n";
                out.close();
                auto p=std::make_unique<Pilot>(testdata);
                auto& r=p->game.response;
                require(!r.deadzone&&!r.triggerFloor&&!r.speedSteer&&p->game.flags==(5|Controls::Raw),"upgrade steering");
                require(r.axisCenter==.03&&r.axisMin==-.95&&r.triggerMax==.93&&p->config.paint==3
                    &&p->game.setup.load.passenger==75,"retain customized controller and car");
                r.speedSteer=true;r.deadzone=.085;p->game.flags=1;
                p->config.steamAxes=1;p->config.tactile.percent[touch::Tires]=135;p->savePreferences();
                p=std::make_unique<Pilot>(testdata);
                require(p->game.flags==1&&p->game.response.speedSteer&&p->game.response.deadzone==.085,"keep explicit shaped controls");
                require(p->config.steamAxes==1&&p->config.tactile.percent[touch::Tires]==135,"save haptic and device settings");
                std::ofstream legacy(testdata/"driver.cfg");
                legacy<<"pg4 2 3 81 0 1 1 1 0 1\n.04 1 .02 .93 .98 -.95 .03 .91 1 5\n270 .65 22 75 0 23 0\n1 80 75 90 85 60 55 95\n";
                legacy.close();
                p=std::make_unique<Pilot>(testdata);
                require(p->config.steamAxes==1&&p->config.tactile.percent[touch::Pads]==95&&
                    p->config.tactile.percent[touch::Triggers]==110,"upgrade trigger trim");
                p->config.tactile.percent[touch::Triggers]=65;p->config.tactile.crisp=false;p->savePreferences();
                p=std::make_unique<Pilot>(testdata);
                require(!p->config.tactile.crisp&&p->config.tactile.percent[touch::Triggers]==65&&p->config.tactile.percent[touch::Pads]==95,
                    "independent trigger and touchpad strength");
                fs::remove(testdata/"driver.cfg");
            }
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            Pilot p(testdata);
            auto view=[&](string name){
                @autoreleasepool{
                    auto hash=p.game.shown().hash();
                    auto f=p.frame(double(width)/height);
                    p.present(render,width,height);
                    render.capture(p.game,f,width,height).png(dir/(name+".png"));
                    require(p.game.shown().hash()==hash,"drawing altered the physical state");
                    std::cerr<<name<<": "<<render.stats().gpu<<" ms GPU\n";
                }
            };
            auto run=[&](int count){for(int i=0;i<count;i++)p.tick(1./60.);};
            auto key=[&](Key k){p.tap(k);};auto& g=p.game;
            auto settle=[&](){
                NSDate* limit=[NSDate dateWithTimeIntervalSinceNow:20];
                while(p.calculation&&[limit timeIntervalSinceNow]>0){
                    @autoreleasepool{
                        [NSThread sleepForTimeInterval:.003];
                        p.tick(0.);
                    }
                }
                require(!p.calculation&&g.lab&&g.lab->end()>0,"impact worker completion");
            };
            auto finishFiles=[&](){
                for(int phase=0;phase<2&&p.shelf.busy();phase++){
                    auto job=p.shelf.job;
                    require(job->ended.get_future().wait_for(std::chrono::seconds(30))==std::future_status::ready,
                            "timed out waiting for background files");
                    p.tick(0.);
                    require(job->ok,"background file operation failed");
                }
                require(!p.shelf.busy()&&p.screen==Screen::Drive,"save followed by immediate restore");
            };
            p.asynchronous=true;
            view("title");
            auto parked=g.car.hash();
            auto panels=[&](){
                key(Key::Reveal);key(Key::Replay);key(Key::Neutral);settle();
                require(g.lab&&g.lab->launch.ajar==Panel::LeftFront&&g.lab->end()==1000&&
                    p.bench.follow==Panel::LeftFront,"open panel tests");
                view("door-catch");
                int jumps=0;
                while(!g.lab->view.state.shell.impactFrame.parts[1].free&&jumps<8){
                    int frame=g.lab->index;
                    key(Key::Accept);
                    require(g.lab->index>frame,"panel timeline advance");
                    view("door-event-"+std::to_string(++jumps));
                }
                require(jumps>=2&&jumps<8,"hinge failure and release");
                auto atBreak=g.shown().hash();
                key(Key::FrameBack);key(Key::FrameNext);
                require(g.shown().hash()==atBreak,"reversible hinge break");
                key(Key::Space);run(70);view("door-flight");
                key(Key::Service);view("door-landed");
                key(Key::Camera);view("door-close");
                key(Key::Park);require(p.bench.follow==Panel::Shell,"follow vehicle again");
                key(Key::Park);require(p.bench.follow==Panel::LeftFront,"follow the separated door");
                key(Key::Five);key(Key::Service);settle();view("bumper-loose");
                require(g.lab->view.state.shell.impactFrame.parts[int(Panel::Nose)].free,"detached cover");
                key(Key::Park);view("lamp-hanging");
                key(Key::Replay);key(Key::Back);
                require(!g.lab&&p.screen==Screen::Home&&g.car.hash()==parked,"cancel panel solve");
            };
            auto doorDrive=[&](){
                p.launch(Mode::Free,Location::Pits);
                key(Key::One);
                double kg=g.car.sprung.kg;
                auto& f=g.car.state.shell.impactFrame;
                auto closures=[&]{
                    for(auto k:{Key::Six,Key::Seven,Key::Eight,Key::Nine,Key::Slower,Key::Faster})key(k);
                };
                closures();run(155);view("driver-doors");
                require(f.moving==0x607e&&f.parts[1].angle>.962&&f.parts[3].angle>.965&&
                    f.parts[5].angle>1.17&&f.parts[6].angle>1.50&&!f.hit()&&!f.broken,"open six panels and lift the lamps");
                auto open=g.car.hash();key(Key::Save);key(Key::Reset);key(Key::Load);finishFiles();
                require(g.car.hash()==open&&abs(g.car.sprung.kg-kg+123.78)<1.e-6,"reload eight carriers and reduced mass");
                closures();run(159);view("driver-closed");
                require(!f.moving&&g.car.sprung.kg==kg&&!f.hit()&&!f.broken,"close all six panels");
            };
            if(argc>4&&string(argv[4])=="panels"){
                panels();doorDrive();return 0;
            }
            key(Key::Reveal);require(g.lab&&p.screen==Screen::Lab,"open crash lab");
            require(!!p.calculation,"asynchronous launch");
            view("solving");settle();view("approach");run(115);view("lab-impact");
            int beforeHelp=g.lab->index;
            key(Key::Help);run(36);view("lab-controls");key(Key::Back);
            require(g.lab&&!p.bench.help&&g.lab->index==beforeHelp,"lab help must preserve the frame");
            key(Key::Reset);require(!g.lab->playing&&g.lab->index==g.lab->clip.peakForce,"jump to peak");
            view("lab-peak");
            auto spanClick=[&](Click what,int index){
                for(auto& h:p.hits)if(h.kind==what&&h.index==index){
                    auto r=h.area;
                    p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                require(false,"dimension view button");
            };
            key(Key::Rear);key(Key::Reset);view("ruler-opening");
            const auto& ruler=p.bench.ruler;
            require(ruler.active()&&ruler.plane()==SheetView::LeftDoor&&g.lab->index==ruler.series().peak,"measure opening");
            spanClick(Click::Sheet,int(SheetView::Floor));view("ruler-floor");
            spanClick(Click::Span,0);key(Key::Save);
            require(ruler.selected==17,"previous span wraps within sheet");
            key(Key::Load);require(!ruler.selected,"cycle floor spans");
            spanClick(Click::Sheet,int(SheetView::Top));
            key(Key::Tow);view("ruler-top");key(Key::Camera);view("ruler-dash");
            key(Key::Inspect);require(ruler.plane()==ruler.data.largest(),"pick largest dimension change");
            key(Key::Rear);require(!ruler.active(),"back from ruler");
            key(Key::Options);view("post-custom");key(Key::Options);
            require(!p.bench.map.active&&p.bench.map.pole&&!p.bench.map.matched,"custom print without data overlay");
            auto joint=[&](int link){
                for(auto& h:p.hits)if(h.kind==Click::Fastener&&h.index==link&&h.area.x<320){
                    auto r=h.area;
                    p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();
                    require(p.bench.probe.joint==link,"connection selected by click");
                    key(Key::Reset);
                    require(g.lab->index==p.bench.probe.peakForce&&p.bench.probe.peakForce>0,"local connection peak");
                    return;
                }
                require(false,"connection button");
            };
            const auto& lf=frameDef().closures[0];
            const auto& latch=frameDef().links[lf[2]];
            p.measurePanel(frameDef().patch[latch.a].zone==Zone::DoorEnd?latch.a:latch.b);
            view("probe-door");joint(lf[2]);view("probe-latch");joint(lf[1]);view("probe-hinge");
            key(Key::Inspect);key(Key::Reset);
            require(p.bench.showTarget(*g.lab),"target present during compression");
            key(Key::Reverse);require(!p.bench.showTarget(*g.lab),"hide pole with one press");
            key(Key::Reverse);require(p.bench.showTarget(*g.lab),"restore pole");
            p.bench.barrier=0;
            key(Key::Service);view("lab");
            require(!p.bench.showTarget(*g.lab),"automatic post-impact inspection");
            key(Key::Reverse);require(p.bench.showTarget(*g.lab),"restore pole from automatic inspection");
            p.bench.barrier=0;
            key(Key::Camera);view("lab-detail");key(Key::Ghost);view("original");key(Key::Ghost);
            key(Key::Camera);key(Key::Telemetry);view("lab-deformation");
            auto pick=[&](int i){
                auto f=p.frame(p.width/p.height);auto& c=f.camera;
                V at=frameDef().patch[i].at+pg::travel(g.shown().state.shell.impactFrame,i);
                V d=f.interpolated->pose*at-c.position;
                V front=unit(c.target-c.position),right=unit(cross(front,c.up)),up=cross(right,front);
                double scale=.5*p.height/std::tan(.5*c.fov*deg)/dot(front,d);
                p.mouse(p.width*.5*(1.+c.shift)+scale*dot(d,right),p.height*.5-scale*dot(d,up),1);p.release();
            };
            key(Key::Inspect);int pickedNode=p.bench.probe.id;
            auto& deepest=g.lab->clip.trace[g.lab->clip.peakOffset];
            require(pickedNode>=0&&pickedNode==deepest.point&&p.bench.probe.peakOffset==g.lab->clip.peakOffset&&
                    abs(p.bench.probe.samples[g.lab->clip.peakOffset].travel-deepest.travel)<1.e-6&&
                    p.bench.probe.samples.back().travel>.12,"deepest patch agrees with the peak frame after rebound");
            key(Key::Inspect);pick(pickedNode);
            require(p.bench.probe&&frameDef().patch[p.bench.probe.id].zone==Zone::FrontDoor,"pick driver door");
            view("probe");key(Key::Reset);view("probe-force");
            key(Key::Export);require(fs::is_regular_file(testdata/"impact-patches.csv"),"patch export");
            require(fs::is_regular_file(testdata/"impact-dimensions.csv"),"body dimension export");
            run(195);
            key(Key::Inspect);key(Key::Service);
            key(Key::S);key(Key::Tow);view("section");
            key(Key::Camera);
            require(p.bench.cutAxis==0&&p.bench.level>1.2&&p.bench.level<1.6,"cut across pole axis");
            view("section-pole");
            auto level=p.bench.level;
            key(Key::Load);require(abs(p.bench.level-level-.025)<1.e-6,"advance X plane by 25 mm");
            key(Key::Accept);require(p.bench.level==level,"recenter X plane");
            key(Key::Camera);require(p.bench.cutAxis==1,"longitudinal cut");
            key(Key::Camera);require(p.bench.cutAxis==2,"return to plan");
            key(Key::Inspect);key(Key::S);key(Key::S);view("section-pick");
            p.mouse(p.width*.6,p.height*.235);p.scroll(13);view("section-zoom");
            key(Key::Load);key(Key::Camera);key(Key::S);key(Key::Inspect);key(Key::Service);
            key(Key::Telemetry);view("lab-contact");
            key(Key::Telemetry);view("lab-structure");key(Key::Telemetry);view("lab-materials");
            int guard=-1;
            for(int i=frameDef().outer;i<int(frameDef().patch.size());++i){
                auto& d=frameDef().patch[i];
                if(d.zone==Zone::DoorBar&&d.at.y>0&&d.at.x>1.36&&d.at.x<1.58){guard=i;break;}
            }
            require(guard>=0,"left door guard");pick(guard);
            require(p.bench.probe&&frameDef().patch[p.bench.probe.id].zone==Zone::DoorBar,"structural pick through skin");
            view("probe-beam");
            key(Key::Tow);require(g.lab->index==p.bench.probe.peakOffset,"follow structural peak");
            key(Key::Inspect);key(Key::Service);
            key(Key::Events);require(p.bench.bearings(),"inner load view");
            key(Key::Inspect);
            require(p.bench.probe&&p.bench.probe.firstBearing>0&&p.bench.probe.peakBearing>0,"automatic layer contact selection");
            int opposing=g.lab->view.state.shell.impactFrame.bearing[p.bench.probe.id].other;
            key(Key::Events);require(p.bench.probe.id==opposing,"follow bearing partner");
            view("probe-bearing");
            key(Key::Reset);require(g.lab->index==p.bench.probe.peakBearing,"jump to peak load between layers");
            key(Key::Inspect);key(Key::Service);
            key(Key::Telemetry);key(Key::Camera);view("lab-top");
            key(Key::Camera);view("lab-cabin");
            p.mouse(p.scrubX+.21*p.scrubW,p.height-123,1);p.drag(p.scrubX+.79*p.scrubW,0,500,0);p.release();
            require(abs(g.lab->index-.79*g.lab->end())<=.5,"scrub");
            key(Key::Seven);key(Key::Up);key(Key::D);key(Key::Eight);key(Key::Three);key(Key::Reset);settle();
            require(!g.lab->playing&&g.lab->launch.kind==ImpactCase::Wall&&g.lab->index==g.lab->clip.peakForce,"stale launch or lost peak request");
            view("lab-wall");key(Key::Service);view("lab-wall-end");
            key(Key::Rear);key(Key::Reset);view("ruler-rails");
            require(ruler.plane()==SheetView::Front&&ruler.series().remaining< -20,"front closure measurement");
            key(Key::Camera);view("ruler-tail");key(Key::Rear);key(Key::Service);
            require(g.lab->view.state.lighting.signal==Controls::Hazards,"auto hazards on electrical isolation");
            p.measurePanel(frameDef().assemblies[0].pickup[0]);
            view("probe-lamp");
            joint(frameDef().assemblies[0].link[1]);view("probe-lug");
            key(Key::Export);require(fs::file_size(testdata/"impact-mounts.csv")>1500,"mount history");
            require(fs::file_size(testdata/"impact-absorbers.csv")>4000,"absorber history");
            key(Key::Inspect);run(195);
            key(Key::S);key(Key::Reset);view("section-wall");key(Key::Camera);
            require(p.bench.cutAxis==1,"cut along frontal strike");view("section-long");key(Key::S);
            key(Key::Telemetry);key(Key::Telemetry);key(Key::Telemetry);key(Key::Tow);
            require(p.bench.structural()&&g.lab->index==g.lab->clip.peakStructure,"inner movement timeline");
            key(Key::Inspect);
            require(p.bench.probe.id>=frameDef().outer,"interior maximum must select a frame component");
            key(Key::Inspect);
            auto& def=frameDef();
            p.measurePanel(def.flanges[0][1]);view("probe-unit");joint(def.isolators[0][0]);
            view("probe-isolator");key(Key::Inspect);
            key(Key::Telemetry);key(Key::Telemetry);key(Key::Telemetry);
            key(Key::Two);key(Key::Service);key(Key::Strip);settle();
            require(g.lab->launch.kind==ImpactCase::HeadOn&&g.lab->index==g.lab->end()&&p.bench.strip==1&&
                    !p.bench.showTarget(*g.lab),"async front cutaway and end seek");
            auto folded=g.shown().hash();
            view("lab-uncovered");key(Key::Strip);view("lab-unlined");
            key(Key::Strip);view("lab-front");
            key(Key::Ghost);view("lab-front-new");key(Key::Ghost);
            key(Key::Strip);view("lab-beam");key(Key::Strip);view("lab-core");
            require(p.bench.strip==5&&g.shown().hash()==folded,"cutaway keeps the impact state");
            auto nearest=[&](Zone z,V target){
                int id=-1;double distance=1.e6;
                for(int i=0;i<int(def.patch.size());++i)if(def.patch[i].zone==z){
                    double d=norm2(def.patch[i].at-target);
                    if(d<distance){distance=d;id=i;}
                }
                require(id>=0,"missing probe station");return id;
            };
            pick(nearest(Zone::Cooling,{3.257,0,.517}));
            require(p.bench.probe&&def.patch[p.bench.probe.id].zone==Zone::Cooling,"pick exposed cassette");
            view("probe-cooling");key(Key::Strip);
            require(!p.bench.strip&&!p.bench.probe,"front body reassembled");
            p.measurePanel(nearest(Zone::Hood,{3.12,0,.8}));view("probe-hood");
            joint(def.closures[4][2]);view("probe-catch");key(Key::Inspect);
            key(Key::Seven);settle();view("mpdb-ready");key(Key::Reset);view("mpdb-peak");key(Key::Service);view("mpdb");
            key(Key::S);key(Key::Reset);view("section-mpdb");key(Key::S);key(Key::Service);
            require(g.lab->view.state.trolley.maxSet>.20,"frontal trolley crush");
            key(Key::Eight);settle();view("side-ready");key(Key::Reset);view("side-peak");key(Key::Service);view("side");
            require(g.lab->view.state.trolley.side()&&g.lab->view.state.trolley.maxSet>.20,"side trolley crush");
            key(Key::Export);require(fs::is_regular_file(testdata/"impact.csv"),"export impact");
            key(Key::Nine);key(Key::Reset);settle();
            require(g.lab->clip.signals.study==Study::Mobile&&g.lab->view.state.trolley.crab(),"US moving barrier");
            view("reference-cart");key(Key::One);key(Key::Reset);settle();
            require(g.lab->clip.signals.study==Study::Pole&&!g.lab->playing,"switch comparison runs");
            view("reference-side");key(Key::Park);key(Key::Reset);view("reference-pole");
            key(Key::Map);key(Key::Reset);view("reference-locations");
            int discs=0;
            for(auto& h:p.hits)if(h.kind==Click::Pickup){
                ++discs;
                if(h.index==4){auto r=h.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();}
            }
            require(p.bench.pickups&&p.bench.channel==4&&discs==9,"choose mid B-post sensor");
            key(Key::Reset);view("reference-bpost");
            key(Key::Map);key(Key::Park);
            auto cell=[&](int i){
                for(auto& h:p.hits)if(h.kind==Click::Cell&&h.index==i){
                    auto r=h.area;
                    p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                require(false,"grid control missing");
            };
            key(Key::Options);key(Key::Reset);view("post-map");
            require(p.bench.map.active&&p.bench.map.pole&&p.bench.map.matched==8,"eight post support loads");
            cell(0);key(Key::Reset);view("post-support");
            require(p.bench.map.matched==1&&p.bench.map.selection==0,"select single pin");
            cell(PoleGrid::cells+1);key(Key::Service);view("post-impulse");
            require(p.bench.map.matched==2&&p.bench.map.cumulative,"pair of readings");
            auto& field=g.lab->clip.signals.pole.impulse[Pulse::end].print;
            int square=PoleGrid::cells+PoleGrid::faces+int(std::max_element(field.begin(),field.end())-field.begin());
            cell(square);key(Key::Reset);view("post-pixel");
            require(p.bench.map.selection==square&&p.bench.map.curve.model.stats[1].peak>.08,"select pole surface");
            key(Key::Inspect);key(Key::Options);require(!p.bench.map.active,"return from pole view");
            key(Key::Export);require(fs::file_size(testdata/"impact-15629.csv")>5000,"export pole sensors");
            require(fs::file_size(testdata/"impact-pole.csv")>5000&&fs::file_size(testdata/"impact-print.csv")>5000,
                    "export post support and contact tables");
            key(Key::Two);settle();key(Key::Reset);
            require(g.lab->clip.signals.study==Study::Wall&&abs(g.lab->clip.signals.mass-2035)<.1,"AWD wall test");
            view("reference-force");key(Key::Down);key(Key::Reset);view("reference-wall");
            key(Key::Up);key(Key::Up);key(Key::Up);key(Key::Reset);
            require(g.lab->clip.signals.station(p.bench.channel)&&g.lab->clip.signals.station(p.bench.channel)->number==96,
                    "select drive unit channel");
            view("reference-unit");key(Key::Park);key(Key::Park);
            key(Key::Map);
            require(p.bench.map.active&&p.bench.map.matched==163,"open wall grid");
            key(Key::Reset);
            require(p.bench.map.sampleTime(g.lab->current().ms)==p.bench.map.curve.model.stats[1].at,
                "grid cursor selects actual signal peak sample");
            view("wall-grid");
            cell(3*16+4);
            require(p.bench.map.matched==1&&p.bench.map.title=="Cell H-05","cell selection");
            key(Key::Reset);view("wall-cell");
            cell(WallGrid::size+3);
            require(p.bench.map.count==16&&p.bench.map.title=="Row H","row selection");
            key(Key::Service);view("wall-row");
            cell(WallGrid::size+11+4);require(p.bench.map.count==11,"column selection");
            cell(12);
            require(p.bench.map.matched==0,"missing cell mask");
            view("wall-gap");key(Key::Inspect);view("wall-impulse");
            key(Key::Export);require(fs::file_size(testdata/"impact-15620-grid.csv")>500000,"export wall sensors");
            key(Key::Map);require(!p.bench.map.active,"return to wall view");
            key(Key::Four);settle();view("overlap-right");
            require(g.lab->launch.small()&&g.lab->clip.intrusion.hand<0&&!g.lab->clip.signals,
                "right overlap uses post-test readings without a sensor trace");
            key(Key::Reset);view("overlap-peak");
            key(Key::Tow);view("overlap-crush");
            key(Key::Map);key(Key::Reset);view("overlap-opening");
            auto& bay=g.lab->clip.intrusion;
            require(p.bench.footwell==Compartment::Lower&&g.lab->index==bay.peak(Compartment::Lower),"hinge peak");
            spanClick(Click::Footwell,Compartment::Foot);key(Key::Camera);key(Key::Service);view("overlap-foot");
            require(p.bench.footwell==Compartment::Foot&&p.bench.projection==1&&g.lab->index==g.lab->end(),
                "select footrest, rotate the view and show the residual");
            key(Key::Export);require(fs::file_size(testdata/"impact-footwell.csv")>100000&&
                fs::file_size(testdata/"impact-wheels.csv")>100000,"footwell and wheel export");
            key(Key::Map);key(Key::Service);view("overlap-after");
            key(Key::Five);settle();key(Key::Map);key(Key::Reset);view("overlap-left");
            require(g.lab->clip.intrusion.hand==1&&p.bench.footwell==Compartment::Lower&&
                g.lab->clip.spec.load.rearDriveOnly()&&g.lab->view.state.wheels[0].detached,"left overlap");
            key(Key::Nine);settle();require(!g.lab->clip.signals&&g.lab->launch.kind==ImpactCase::Side,"exit comparison");
            key(Key::Seven);key(Key::Back);
            require(!p.calculation&&p.screen==Screen::Home&&!g.lab&&p.ticks==0&&g.car.hash()==parked,"lab changed drive");
            if(argc>4)return 0;
            panels();
            key(Key::Inspect);require(p.screen==Screen::Studio,"car studio");
            view("studio");key(Key::Two);view("driver");key(Key::Three);view("cabin");
            key(Key::Four);view("wheel");key(Key::Five);view("lights");
            key(Key::Space);view("unlit");key(Key::Space);
            key(Key::Six);run(36);
            double midway=p.frame(1.78).bonnet;
            require(midway>.37&&midway<1.01,"articulated hood");
            run(36);view("frunk");
            key(Key::Seven);view("service");
            require(p.frame(1.78).service&&p.frame(1.78).bonnet>1.17,"hood service position");
            key(Key::Eight);run(80);view("panels");
            auto spread=p.frame(1.78);
            require(spread.exploded&&spread.offsets[int(Panel::LeftFront)].p.y>1.15&&
                    spread.offsets[int(Panel::Nose)].p.x>1.35&&!spread.bonnet,"split carriers");
            key(Key::Nine);run(76);view("open");
            auto open=p.frame(1.78);
            require(open.exploded&&open.bonnet>1.17&&open.offsets[int(Panel::LeftRear)].r.a.y<-.85,"door opening");
            key(Key::Nine);run(52);
            require(!p.frame(1.78).exploded&&!p.frame(1.78).bonnet,"close all");
            key(Key::One);run(55);
            require(!p.frame(1.78).service&&!p.frame(1.78).bonnet,"lower and latch");
            p.mouse(p.width*.61,p.height*.53,1);p.drag(721,481,386,5);p.release();p.scroll(1);
            key(Key::Overlay);
            for(int i=0;i<finishCount;i++){p.config.paint=i;view("finish-"+std::to_string(i));}
            p.config.paint=0;key(Key::Overlay);key(Key::Back);
            require(p.screen==Screen::Home&&p.ticks==0,"studio changed physics");
            key(Key::Down);key(Key::Accept);
            require(p.screen==Screen::Stations,"station shortcut");
            for(int i=0;i<14;i++)key(Key::Down);
            key(Key::Space);view("stations");
            key(Key::Back);key(Key::Events);view("events");key(Key::Back);
            key(Key::Options);view("setup");key(Key::Telemetry);key(Key::Telemetry);view("input");
            key(Key::Help);view("haptics");require(p.page==3,"direct haptics shortcut");
            key(Key::Camera);require(!p.config.tactile.crisp,"compare with previous click");
            key(Key::Camera);require(p.config.tactile.crisp,"return to default click");
            {
                auto hash=g.car.hash();int samples=g.run.size();
                p.gamepad=true;
                p.device.brake=1.;run(20);
                require(p.feel.trial.side<0,"preview from held trigger");
                p.device.brake=0.;run(2);
                p.device.brake=1.;run(107);
                require(p.feel.trial.side==0&&p.feel.trial.speed<16.,"ABS exercise did not slow");
                view("wet-stop");
                p.device.brake=0.;run(2);
                p.device.power=1.;run(100);
                require(p.feel.trial.side==1&&p.feel.trial.speed>.1,"ice launch stayed still");
                view("ice-launch");
                p.focus(false);require(p.feel.trial.side<0,"exercise active while away");p.focus(true);run(20);
                require(p.feel.trial.side<0,"exercise restarted on focus");
                p.device.power=0.;p.gamepad=false;run(1);
                require(g.car.hash()==hash&&g.run.size()==samples,"pedal exercise changed saved drive");
            }
            key(Key::Space);run(20);require(p.feel.test>0,"start test sequence");
            key(Key::Space);require(p.feel.test<0,"stop test");
            for(int i=0;i<32;i++)key(Key::Left);
            key(Key::Space);require(!p.config.vibrate&&p.feel.test<0,"disabled haptics");
            key(Key::Reset);require(p.config.vibrate&&p.config.tactile==touch::Settings{},"restore tactile settings");
            key(Key::Space);p.focus(false);require(p.feel.test<0,"cancel test on focus loss");p.focus(true);
            key(Key::Telemetry);view("display-sound");key(Key::Back);
            key(Key::Help);view("controls");key(Key::Back);
            p.key(Key::W);run(1);view("free");
            auto& lamps=g.car.state.lighting;
            key(Key::FrameBack);run(3);
            require(lamps.flash(g.car.state.clock)==Controls::LeftTurn,"left signal");
            view("signal-left");
            key(Key::FrameNext);key(Key::Lamps);run(2);
            require(lamps.flash(g.car.state.clock)==Controls::RightTurn&&lamps.dark(),"right signal and lamps");
            key(Key::Lamps);key(Key::Hazards);run(2);
            require(lamps.flash(g.car.state.clock)==Controls::Hazards&&!lamps.dark(),"manual hazards");
            run(28);require(!lamps.flash(g.car.state.clock),"flasher clock");
            key(Key::Hazards);run(114);require(!lamps.signal,"cancel hazards");
            require(p.ticks==1250&&g.car.speed()>14,"keyboard launch, 500 Hz");
            view("acceleration");key(Key::Camera);view("cockpit");
            key(Key::Camera);key(Key::Telemetry);view("hood");key(Key::One);
            p.key(Key::W,false);key(Key::Back);view("pause");
            auto h=g.car.hash();run(1);require(g.car.hash()==h,"pause mutated car");
            key(Key::Save);key(Key::Reset);key(Key::Load);finishFiles();require(g.car.hash()==h,"restore did not recover state");
            key(Key::Replay);run(45);key(Key::Space);view("replay");
            int k=g.playHead;key(Key::FrameNext);require(g.playHead==k+1,"frame step");
            key(Key::Accept);require(p.screen==Screen::Drive&&g.run.size()==0,"replay takeover");
            key(Key::Map);p.station=stationIndex(Location::Curb);p.cursor=p.station;p.flying=true;key(Key::Accept);
            run(340);key(Key::Inspect);view("inspect");key(Key::Space);view("suspension");key(Key::Back);
            key(Key::Tow);require(g.loc==Location::Pits,"tow");key(Key::Service);key(Key::Events);
            p.cursor=1;key(Key::Accept);p.key(Key::W);run(930);p.key(Key::W,false);
            std::cerr<<"Sprint "<<int(g.mode)<<" screen "<<int(p.screen)<<" "<<g.progress.result.message<<" t "<<g.progress.ticks*spec::tick<<" x "<<g.car.frame().p.x<<" y "<<g.car.frame().p.y<<" v "<<g.car.speed()*3.6<<"\n";
            require(p.screen==Screen::Result&&g.progress.result.valid,"400m via keyboard");view("result");
            p.launch(Mode::Compare);run(230);require(p.screen==Screen::Result&&g.blind(),"first blind run");
            key(Key::Accept);run(230);require(p.compareMask==3&&g.blind(),"second blind run");view("guess");key(Key::A);view("compare");
            require(g.guess==0&&!g.blind(),"guess A and reveal");auto beforeLab=g.car.hash();
            key(Key::Telemetry);view("fork");
            require(g.studying(),"inspect fork");int peak=g.study->index;key(Key::FrameBack);
            require(g.study->index==peak-1,"fork seek");key(Key::Two);key(Key::Space);run(60);view("history");
            key(Key::Three);view("matched");key(Key::Four);view("repaired");key(Key::Back);
            require(g.car.hash()==beforeLab&&!g.studying(),"inspection must not change live state");
            p.launch(Mode::Free,Location::Wall,true);run(584);p.diagnostics=0;view("crash");
            auto crashHash=g.car.hash();
            key(Key::Reveal);settle();require(g.lab&&g.lab->clip.fromDrive,"review own impact");
            view("own-impact");key(Key::Reset);auto impactHash=g.shown().hash();
            key(Key::FrameBack);key(Key::FrameNext);
            require(impactHash==g.shown().hash(),"reverse and forward at contact");
            key(Key::One);key(Key::Zero);key(Key::Reset);settle();
            require(impactHash==g.shown().hash(),"preserve drive clip across other tests");
            key(Key::Back);require(p.screen==Screen::Drive&&g.car.hash()==crashHash,"impact review changed drive");
            p.launch(Mode::Free,Location::Target,true);
            for(int i=0;i<5100;++i)p.step({});
            auto foamHash=g.car.hash();
            key(Key::Reveal);settle();key(Key::Reset);
            require(g.lab->clip.fromDrive&&g.lab->view.state.shell.barrierCrush>.02,"deformable target in drive history");
            view("foam-during");key(Key::Service);view("foam-after");key(Key::Back);
            require(g.car.hash()==foamHash,"inspection retains barrier crush");
            p.launch(Mode::Free,Location::Ditch,true);
            for(int i=0;i<5000;i++){
                Driver u{};u.analog=true;u.power=i<1600?.47:0.;p.step(u);
            }
            auto rollHash=g.car.hash();view("rollover");
            key(Key::Reveal);settle();
            require(g.lab->clip.ground()&&p.bench.strikes.size()>=2,"ground contact in drive history");
            key(Key::Reset);view("roll-impact");auto saved=g.shown().hash();
            key(Key::A);key(Key::Reset);settle();view("roll-earlier");
            key(Key::D);key(Key::Reset);settle();require(g.shown().hash()==saved,"return to a later hit");
            while(p.bench.impactIndex>1)key(Key::A);
            key(Key::Reset);settle();view("roll-ditch");
            key(Key::Back);require(g.car.hash()==rollHash,"rollover remains intact after measurement");
            doorDrive();
            p.focus(false);require(p.screen==Screen::Pause,"focus protection");
            std::ofstream out(dir/"client.md");
            out<<"# Native client\n\nThe scripted station picker, input mapping, 500 Hz grouping, pause, restore, replay step and takeover, inspection, tow, service, standing 400 m, comparison, loss of focus and render hash tests passed. The lab tests exercised both moving barriers, point selection under the skin, section views, data export and replay of several separate hits during a rollover.\n";
            return 0;
        }catch(std::exception& e){std::cerr<<"Failed: "<<e.what()<<"\n";return 1;}
    }
}

