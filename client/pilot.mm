#include "pilot.hpp"
#include "weather.hpp"
#include "playground.hpp"
#include "stack_view.hpp"
#include "rear.hpp"
#include "guide.hpp"
#include "driver_log.hpp"
#include "driveclock.hpp"
#include "bay.hpp"
#include "panelview.hpp"
#include "draw.hpp"
#include <fstream>
#include <chrono>
#include <sstream>
namespace pg::art {
using ui::fmt;
using std::chrono::steady_clock;
namespace {
double ms(steady_clock::time_point from){return std::chrono::duration<double,std::milli>(steady_clock::now()-from).count();}
string yes(bool b){return b?"On":"Off";}
constexpr uint32_t aids[]={Controls::NoTC,Controls::NoESC,Controls::NoABS,Controls::NoHold,Controls::Coast,Controls::Chill,Controls::SensorNoise};
constexpr const char* assistName[]={"Traction control","Stability control","Anti-lock brakes","Hold at rest","Lift-off","Drive response","Sensor noise"};
void disqualify(Game& g){
    g.drill.reset();g.timing={};g.sections.clear();
    g.day={};g.mode=Mode::Free;g.progress={};g.progress.last=g.car.frame().p;
    g.guide={};g.lap={};g.best={};g.ghost={};
}
}
Pilot::Pilot(fs::path dir):game(std::move(dir)){
    album.book.open(game.data);
    hasDrive=library::any(game.data);
    bindings.current.load(game.data);
    loadPreferences();resetFrame();
}
void Pilot::loadPreferences(){
    if(game.data.empty())return;
    std::ifstream in(game.data/"driver.cfg");
    string tag;Settings v;Response r;uint32_t flags=0;Setup s;
    if(!(in>>tag>>v.paint>>v.view>>v.volume>>v.mute>>v.stabilize>>v.mirror>>v.vibrate>>v.ghost>>v.zoom
        >>r.deadzone>>r.sensitivity>>r.triggerFloor>>r.triggerMax>>r.brakeMax>>r.axisMin>>r.axisCenter>>r.axisMax>>r.speedSteer>>flags
        >>s.coldKPa>>s.initialSOC>>s.packC>>s.load.passenger>>s.load.ballast>>s.road.air>>s.road.wind.y)||(tag!="pg2"&&tag!="pg3"&&tag!="pg4"&&tag!="pg5"&&tag!="pg6"&&tag!="pg7"))return;
    if(tag=="pg4"||tag=="pg5"||tag=="pg6"||tag=="pg7"){
        if(!(in>>v.steamAxes)||v.steamAxes<0||v.steamAxes>2)return;
        int n=tag=="pg4"?int(touch::Triggers):int(touch::Groups);
        for(int i=0;i<n;++i){
            int& level=v.tactile.percent[i];
            if(!(in>>level)||level<0||level>150)return;
        }
        // The extra field at the end of pg5 is optional for older installs.
        int shape;
        if((tag=="pg5"||tag=="pg6"||tag=="pg7")&&(in>>shape)&&(shape==0||shape==1))v.tactile.crisp=bool(shape);
        // Missing or malformed display values fall back independently so
        // a driver never loses their calibration or car preferences.
        if(tag=="pg6")v.video.load(in);
        if(tag=="pg7"){
            // Read extensions on independent lines. A truncated mixer
            // keeps earlier display and device calibration settings.
            std::string row;
            std::getline(in,row);
            if(std::getline(in,row)){std::istringstream q(row);v.video.load(q,true);}
            if(std::getline(in,row)){
                std::istringstream q(row);
                audio::Mixer m;bool ok=true;
                for(auto& value:m.level){
                    int x=0;
                    if(!(q>>x)||x<0||x>125)ok=false;
                    else value=uint8_t(x);
                }
                int night=0,width=0;
                if(ok&&(q>>night>>width)&&night>=0&&night<=1&&width>=0&&width<=2){
                    m.night=uint8_t(night);m.width=uint8_t(width);v.mixer=m;
                }
            }
            int distance=0,movement=0;
            if(std::getline(in,row)){
                std::istringstream q(row);
                if((q>>distance>>movement)&&distance>=75&&distance<=150&&movement>=0&&movement<=100){
                    v.distance=distance;v.movement=movement;
                }
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int kit=0,trim=0;
                if((q>>kit>>trim)&&Suspension::valid(kit,trim))s.load.kit={Package(kit),int8_t(trim)};
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int sky=0,worn=0;
                if((q>>sky>>worn)&&sky>=0&&sky<int(Weather::Count)&&worn>=0&&worn<=65){
                    s.road.weather=Weather(sky);s.load.worn=uint8_t(worn);
                }
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int on=1;std::string field;
                if((q>>field>>on)&&field=="highlights"&&(on==0||on==1))album.book.enabled=on;
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int motors=0,clutch=0;std::string field;
                if((q>>field>>motors>>clutch)&&field=="axles"&&motors>=0&&motors<int(Motors::Count)&&clutch>=0&&clutch<int(Clutches::Count)){
                    s.load.drive.set(Motors(motors));s.load.drive.set(Clutches(clutch));
                }
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int guide=0;std::string field;
                if((q>>field>>guide)&&field=="gold"&&guide>=0&&guide<=2)v.goldGuide=guide;
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int a=0,b=0;std::string field;
                if((q>>field>>a>>b)&&field=="tires"&&a>=0&&a<TireSet::count&&b>=0&&b<TireSet::count)
                    s.load.tires={Compound(a),Compound(b)};
            }
            if(std::getline(in,row)){
                std::istringstream q(row);int m=0;std::string field;
                if((q>>field>>m)&&field=="notes"&&m>=0&&m<int(pace::Mode::Count))v.mountainNotes=pace::Mode(m);
            }
        }
    }
    if(!v.vibrate)v.tactile.percent[touch::Master]=0;
    v.vibrate=v.tactile.percent[touch::Master]>0;
    if(v.paint<0||v.paint>=finishCount||v.view<0||v.view>4||v.volume<0||v.volume>100||!(v.zoom>=.75&&v.zoom<=1.35)||
        !(r.deadzone>=0&&r.deadzone<.5&&r.sensitivity>=.2&&r.sensitivity<=2&&r.triggerFloor>=0&&r.triggerFloor<.5&&r.triggerMax>.5&&r.triggerMax<=1.1&&r.brakeMax>.5&&r.brakeMax<=1.1&&
        r.axisMin>=-1.1&&r.axisMin<-.2&&r.axisMax>.2&&r.axisMax<=1.1&&abs(r.axisCenter)<=.2&&
        s.coldKPa>=175&&s.coldKPa<=360&&s.initialSOC>=0&&s.initialSOC<=1&&s.packC>=-20&&s.packC<=56&&
        s.load.passenger>=0&&s.load.passenger<=120&&s.load.ballast>=0&&s.load.ballast<=180&&s.road.air>=-20&&s.road.air<=45&&abs(s.road.wind.y)<=20))return;
    if(tag=="pg2"){
        // Migrate the old built-in curves without losing axis calibration,
        // driver aids, vehicle setup or any intentional dead zones.
        flags|=Controls::Raw;r.speedSteer=false;
        if(r.deadzone==.075)r.deadzone=0.;
        if(r.triggerFloor==.025)r.triggerFloor=0.;
    }
    config=v;game.response=r;game.flags=flags&255;game.ghostOn=config.ghost;
    s.road.pavement=s.road.air;game.setup=s;
    if(screen==Screen::Home&&!game.run.size())game.restart(Mode::Free,Location::Loop);
}
void Pilot::savePreferences()const{
    if(game.data.empty())return;
    auto& driver=shelf.watching()?*shelf.parked:game;
    auto& v=config;auto& r=driver.response;auto& s=driver.setup;
    std::ofstream out(game.data/"driver.cfg.new");
    out<<"pg7 "<<v.paint<<" "<<v.view<<" "<<v.volume<<" "<<v.mute<<" "<<v.stabilize<<" "<<v.mirror<<" "<<v.vibrate<<" "<<v.ghost<<" "<<v.zoom<<"\n"
        <<r.deadzone<<" "<<r.sensitivity<<" "<<r.triggerFloor<<" "<<r.triggerMax<<" "<<r.brakeMax<<" "<<r.axisMin<<" "<<r.axisCenter<<" "<<r.axisMax<<" "<<r.speedSteer<<" "<<driver.flags<<"\n"
        <<s.coldKPa<<" "<<s.initialSOC<<" "<<s.packC<<" "<<s.load.passenger<<" "<<s.load.ballast<<" "<<s.road.air<<" "<<s.road.wind.y<<"\n"
        <<v.steamAxes;
    for(int level:v.tactile.percent)out<<" "<<level;
    out<<" "<<v.tactile.crisp<<"\n";
    v.video.save(out);
    for(auto x:v.mixer.level)out<<int(x)<<" ";
    out<<int(v.mixer.night)<<" "<<int(v.mixer.width)<<"\n"<<v.distance<<" "<<v.movement<<"\n"
       <<int(s.load.kit.type)<<" "<<int(s.load.kit.trim)<<"\n"
       <<int(s.road.weather)<<" "<<int(s.load.worn)<<"\n"<<"highlights "<<album.book.enabled<<"\n"
       <<"axles "<<int(s.load.drive.motors())<<" "<<int(s.load.drive.clutches())<<"\n"<<"gold "<<v.goldGuide<<"\n"
       <<"tires "<<int(s.load.tires.front)<<" "<<int(s.load.tires.rear)<<"\n"
       <<"notes "<<int(v.mountainNotes)<<"\n";
    out.close();
    if(out){std::error_code e;fs::rename(game.data/"driver.cfg.new",game.data/"driver.cfg",e);}
}
void Pilot::notify(string t,double duration){
    game.say(std::move(t),duration);noticeLeft=duration;
}
void Pilot::resetFrame(){
    feel.clear();acoustics.clear();
    axes.readAt=0.;commands.clear();
    previous=sample(game.shown());accumulator=0;rig.reset();
    if(!game.retry)game.response.clear();
    driveTime=0;
    releasePedals=(game.timing.staged||game.practiceStart())&&(pressed(Key::Up)||pressed(Key::W)||pressed(Key::Down)||
        pressed(Key::S)||pressed(Key::Space)||pressed(Key::Park)||device.power>.04||device.brake>.04||device.park>.1);
}
void Pilot::toggleMonitor(){
    if(monitor){
        hideHUD=monitor->restoreHidden;
        monitor.reset();
    }else if(screen==Screen::Drive&&!game.blind()){
        monitor=std::make_unique<ControllerView>(hideHUD);
        hideHUD=false;
    }
}
void Pilot::enter(Screen to,int index){
    school.enter(*this,to);
    lastMenu=-1;
    if(screen==Screen::Drive&&to!=Screen::Drive)album.book.finish(game);
    if(screen==Screen::Highlights&&to!=Screen::Highlights)album.abandon();
    if(to!=Screen::Stations&&to!=Screen::Events)album.staged=false;
    passBook=false;
    navigator.planning=false;navigator.preview={};
    if(to==Screen::Home)navigator={};
    if(screen==Screen::Coach)lesson.close(*this);
    if(screen==Screen::Discover)discover.reset();
    if(screen==Screen::Tour)mountains.reset();
    if(to==Screen::Discover&&discoverReturn){
        auto& restore=*discoverReturn;auto& c=restore.controls;
        station=c.station;book=c.book;event=c.event;flying=c.flying;
        loopChoice=c.package;approachAngles=c.aim;dayRow=restore.day;beforeApron=restore.before;
        lastFull=restore.full;lastQuarry=restore.quarry;lastApron=restore.apron;
        lastLoop=restore.loop;lastWorks=restore.works;lastNorth=restore.north;
        discoverReturn.reset();
    }
    if(to==Screen::Drive||to==Screen::Home)discoverReturn.reset();
    if(picker.active()&&to!=Screen::Replay)picker.close(*this);
    if(to!=Screen::Settings)bindings.open=bindings.waiting=false;
    quitPrompt=false;
    testStand.reset();rollingRoad.reset();workshop.open=false;
    if(screen==Screen::Stations&&to!=Screen::Stations)editor.preview.reset();
    if(monitor)toggleMonitor();
    feel.clear();acoustics.clear();
    trialReturn.reset();guideReturn.reset();logReturn.reset();fullPreview=false;listen.reset();
    if(to==Screen::Help)guidePage=0;
    if(to==Screen::Result&&screen==Screen::Drive&&game.mode==Mode::Lap){
        lapSelection=game.drill?game.timing.range:game.timing.suggest();
        marker=game.progress.result.valid?100:0;
        if(!game.drill&&!game.startsAt(lapSelection)){
            for(int i=23;i>=0;i--)if(game.startsAt({i,1})){lapSelection={i,1};break;}
        }
    }
    if(screen==Screen::Help){example.reset();exampleIndex=-1;examplePaused=false;}
    stationChanges=0;stationWeather=game.setup.road.weather;
    carActions=false;resumeProgress=0.;
    axes.readAt=0.;commands.clear();
    if(screen==Screen::Lab&&to!=Screen::Lab){cancelLab();game.lab.reset();rig.reset();}
    if(to==Screen::Lab&&screen!=Screen::Lab)beginLab();
    if(to==Screen::Settings||to==Screen::Events||to==Screen::Help||to==Screen::Stations)origin=screen;
    if(screen==Screen::Comparison&&game.study){game.study->active=false;rig.reset();rig.orbit=2.65;rig.incline=.23;}
    if(to==Screen::Comparison){
        game.study->active=true;game.study->ghost=false;game.study->select(0);
        rig.reset();rig.orbit=0;rig.incline=0;rig.inspectZoom=1;
    }
    if(to==Screen::Studio){
        if(!rig.manual)rig.preset(0);
        rig.showcase=0;rig.clean=false;
    }
    if(screen==Screen::Studio||to==Screen::Home){rig.preset(0);rig.manual=false;rig.lights=true;}
    if(to==Screen::Inspect){
        if(screen!=Screen::Lab)inspectorFrom=screen;
        rig.orbit=tires.active?2.58:.82;rig.incline=tires.active?.72:.235;rig.inspectZoom=1;xray=false;
    }
    if(screen==Screen::Inspect){rig.orbit=2.65;rig.incline=.23;}
    if(screen==Screen::Replay&&to!=Screen::Inspect&&to!=Screen::Replay&&to!=Screen::Lab&&to!=Screen::Repeat)game.review(false);
    if(screen==Screen::Settings&&to!=Screen::Settings){calibrating=false;savePreferences();}
    if(to==Screen::Library){shelf.replace=-1;index=clamp(index,0,library::slots-1);}
    if(to==Screen::Stations){
        if(screen!=Screen::School)editor.open(game);
        index=station;
        offsetCM.fill(0);
        if((origin==Screen::Drive||origin==Screen::Pause)&&stations[station].loc==game.loc&&
           game.mode==Mode::Free&&approachLine::available(game.loc)){
            offsetCM[station]=game.launchCM;
            flying=game.flying;
        }
        if(area()==2&&stations[station].loc==game.loc&&game.round.active()&&
           (origin==Screen::Drive||origin==Screen::Pause)){
            flying=game.flying;
            approachAngles[station-apronFirst]=game.launchAngle;
        }
        if(area()>=3&&(origin==Screen::Drive||origin==Screen::Pause)&&stations[station].loc==game.loc&&(game.stunt.active()||game.crossing.active())){
            flying=game.flying;
            auto kit=game.loopKit;
            loopChoice=!kit?3:kit->type==Package::Circuit?2:kit->trim>0?1:0;
        }
        if(alpine::contains(stations[station].loc)&&stations[station].loc==game.loc&&
           (origin==Screen::Drive||origin==Screen::Pause))flying=game.flying;
        speedStation=-1;customSpeed=0;
        insertMM=(origin==Screen::Drive||origin==Screen::Pause)&&game.loc==Location::Curb?
            int(std::round(1000.*leftCurb(game.car.spec.road))):97;
        if((origin==Screen::Drive||origin==Screen::Pause)&&stations[station].loc==game.loc&&game.entryKmh){
            speedStation=station;customSpeed=game.entryKmh;flying=true;
        }
    }
    showDays=to==Screen::Events&&game.onDay()&&(screen==Screen::Result||screen==Screen::Pause||screen==Screen::Drive);
    if(showDays)index=dayRow=game.day.id;
    else if(to==Screen::Events)index=event;
    if(to==Screen::Replay&&screen!=Screen::Inspect&&screen!=Screen::Lab&&screen!=Screen::Repeat){plot.reset();comparisonPlot.reset();}
    if(to==Screen::Replay||to==Screen::Inspect||screen==Screen::Replay||screen==Screen::Inspect)rig.reset();
    if(to==Screen::Drive||to==Screen::Replay){previous=sample(game.shown());accumulator=0;}
    if(to==Screen::Pause&&game.canRepeatBed())editor.readTracks(game);
    since=0;cursor=index;screen=to;hits.clear();scrub=false;rig.drag=false;
}
void Pilot::launch(Mode mode,Location l,bool roll){
    if(mode==Mode::Trials)game.startTrial((book-1)*series::perPage+event);
    else game.restart(mode,l,roll,screen==Screen::Stations?entrySpeed():0,curbStation()?insertMM:97,shotAngle(),trialKit(),selectedCM(),{},oneDrive()?stationWeather:Weather::Count);
    driveStart();
}
void Pilot::dayMenu(bool on){
    showDays=on;cursor=showDays?dayRow:event;
    lastMenu=-1;hits.clear();
}
void Pilot::driveDay(bool fresh){
    if(game.beginDay(dayRow,!fresh))driveStart();
}
Pilot::Choice Pilot::dayAction(int row)const{
    const auto& d=game.day;
    const bool success=game.progress.result.valid;
    const bool broken=success&&!d.last()&&days::Day::needsService(game.car);
    switch(row){
    case 0:
        if(!success)return Choice::Retry;
        if(d.last())return Choice::Calendar;
        if(broken)return d.canService()?Choice::Service:Choice::Retry;
        return Choice::Advance;
    case 1:return !success||(broken&&!d.canService())?Choice::Free:Choice::Retry;
    case 2:return Choice::Watch;
    case 3:
        if(success&&d.last())return Choice::Free;
        if(success&&d.canService()&&!broken)return Choice::Service;
        if(success&&broken&&d.canService())return Choice::Free;
        return Choice::Again;
    default:return success&&d.last()?Choice::Again:Choice::Calendar;
    }
}
void Pilot::driveStart(){
    racingLine={};
    album.enteredDrive(*this,tracksMenu());
    navigator={};
    tires.active=false;
    game.ghostOn=config.ghost;
    station=stationIndex(game.loc);compareMask=0;
    newStart=false;notify("",0);changed=false;resetFrame();enter(Screen::Drive);
}
void Pilot::openLesson(){
    if(!guide::preview(*this))return;
    GuideReturn restore{cursor,station,book,event,flying,loopChoice,approachAngles};
    auto parent=origin;
    auto& lesson=guide::lesson(*this);
    if(guidePage==1){
        book=1+lesson.id/series::perPage;
        event=lesson.id%series::perPage;
        enter(Screen::Events);
    }else{
        station=stationIndex(guide::location(*this));flying=lesson.rolling;
        int i=(guidePage-1)*guide::rows+cursor;
        enter(Screen::Stations);
        if(i>=guide::special){
            auto& m=guide::motion[i];
            stationWeather=m.weather;
            if(m.speed>0){speedStation=station;customSpeed=int(std::round(m.speed*3.6));}
            if(lineMenu())offsetCM[station]=m.cm;
            if(canAim())approachAngles[station-apronFirst]=0;
            if(packageMenu())loopChoice=0;
        }
    }
    origin=parent;
    guideReturn=restore;
}
void Pilot::back(){
    if(navigator.planning){navigator.key(*this,Key::Back);return;}
    if(screen==Screen::Discover){discover.close(*this);return;}
    if(screen==Screen::Tour){mountains.close(*this);return;}
    if(screen==Screen::School){school.back(*this);return;}
    if(screen==Screen::Highlights){album.close(*this);return;}
    if(screen==Screen::Coach){lesson.close(*this);return;}
    if(screen==Screen::Photo){photo.close(*this);return;}
    if(workshop.open){workshop.open=false;hits.clear();return;}
    if(rollingRoad){
        rollingRoad->pause(*this);rollingRoad.reset();hits.clear();scrub=rig.drag=false;lastMenu=-1;return;
    }
    if(testStand){workshop.open=tireRow();testStand.reset();scrub=rig.drag=false;hits.clear();return;}
    if(screen==Screen::Repeat){experiment.key(*this,Key::Back);return;}
    if(screen==Screen::Replay&&experiment.watching()){experiment.returnToTest(*this);return;}
    if(screen==Screen::Replay&&shelf.watching()){stopWatching();return;}
    if(screen==Screen::Replay&&school.phase==SlideSchool::Review){school.back(*this);return;}
    if(screen==Screen::Library){if(shelf.replace>=0)shelf.replace=-1;else enter(origin,shelf.from);return;}
    if(screen==Screen::Log){enter(origin,logOriginRow);return;}
    if(logReturn&&(screen==Screen::Stations||screen==Screen::Events)){
        auto saved=*logReturn;
        auto& c=saved.controls;
        station=c.station;book=c.book;event=c.event;flying=c.flying;
        loopChoice=c.package;approachAngles=c.aim;
        beforeApron=saved.before;dayRow=saved.day;
        lastFull=saved.full;lastQuarry=saved.quarry;lastApron=saved.apron;
        lastLoop=saved.loop;lastWorks=saved.works;lastNorth=saved.north;
        if(album.staged){album.resume(*this);return;}
        enter(Screen::Log,c.row);
        return;
    }
    if(guideReturn&&(screen==Screen::Stations||screen==Screen::Events)){
        auto context=*guideReturn;
        auto tab=guidePage;
        auto parent=origin;
        station=context.station;book=context.book;event=context.event;flying=context.flying;
        loopChoice=context.package;approachAngles=context.aim;
        enter(Screen::Help,context.row);
        origin=parent;guidePage=tab;return;
    }
    if(picture()&&fullPreview){fullPreview=false;return;}
    if(screen==Screen::Settings&&feel.check.open()){feel.clear();return;}
    if(screen==Screen::Stations&&trialReturn){
        auto restore=*trialReturn;
        auto parent=origin;
        station=restore.station;flying=restore.flying;
        enter(Screen::Settings,restore.row);
        origin=parent;
        return;
    }
    switch(screen){
    case Screen::Home:quitPrompt=!quitPrompt;hits.clear();lastMenu=-1;break;
    case Screen::Studio:enter(Screen::Home);break;
    case Screen::Lab:
        if(bench.help)bench.help=false;
        else enter(bench.from);
        break;
    case Screen::Comparison:enter(Screen::Result);break;
    case Screen::Drive:enter(Screen::Pause);break;
    case Screen::Pause:enter(Screen::Drive);break;
    case Screen::Replay:enter(game.progress.result.ended?Screen::Result:Screen::Drive);break;
    case Screen::Result:if(game.onDay())enter(Screen::Events);else row(rowCount()-1);break;
    case Screen::Inspect:enter(inspectorFrom);break;
    default:
        if(calibrating){calibrating=false;notify("Calibration cancelled");return;}
        enter(origin);break;
    }
}
int Pilot::rowCount()const{
    switch(screen){
    case Screen::Log:return logbook::rows(logPage);
    case Screen::Help:return guide::preview(*this)?guide::rows:0;
    case Screen::Home:return 8+int(hasDrive);
    case Screen::Pause:return 11+int(game.canRepeatBed());
    case Screen::Library:return library::slots;
    case Screen::Events:return showDays?days::count:eventCount;
    case Screen::Stations:return stationCount;
    case Screen::Settings:return page==0?int(CarRows):page==1?int(AssistRows):page==4?10:page>=6?9:8;
    case Screen::Result:return game.mode==Mode::Compare||game.mode==Mode::Trials||(game.mode==Mode::Lap&&!game.drill)?5:4;
    default:return 0;
    }
}
void Pilot::row(int i){
    if(i<0||i>=rowCount())return;
    cursor=i;accept();
}
void Pilot::accept(){
    switch(screen){
    case Screen::Drive:
        if(game.timing.staged&&!releasePedals)game.timing.staged=false;
        if(game.practiceStart()&&!releasePedals)game.match.staged=false;
        break;
    case Screen::Home:
        switch(cursor){
        case 0:launch();break;
        case 1:enter(Screen::Stations);break;
        case 2:discover.open(*this);break;
        case 3:tap(Key::Reveal);break;
        case 4:enter(Screen::Events);break;
        case 5:mountains.open(*this);break;
        case 6:enter(Screen::Settings);break;
        case 7:if(hasDrive){openDrives();break;}[[fallthrough]];
        case 8:enter(Screen::Help);guidePage=1;break;
        }
        break;
    case Screen::Pause:
        if(cursor==2&&game.canRepeatBed()){
            if(game.repeatBed(editor.retryCM)){
                driveStart();noticeLeft=game.noticeTime;
            }
            break;
        }
        switch(cursor-int(cursor>2&&game.canRepeatBed())){
        case 0:enter(Screen::Drive);break;
        case 1:tap(Key::Reset);break;
        case 2:tap(Key::Inspect);break;
        case 3:tap(Key::Replay);break;
        case 4:tap(Key::Reveal);break;
        case 5:enter(Screen::Stations);break;
        case 6:if(game.drill)leaveSection();else enter(Screen::Events);break;
        case 7:enter(Screen::Settings);break;
        case 8:enter(Screen::Help);break;
        case 9:openDrives();break;
        case 10:game.restart(Mode::Free,Location::Loop);resetFrame();enter(Screen::Home);break;
        }break;
    case Screen::Library:libraryKey(Key::Accept);break;
    case Screen::Studio:launch();break;
    case Screen::Lab:labKey(bench.help||bench.sectionView||bench.follow!=Panel::Shell?Key::Accept:Key::Space);break;
    case Screen::Comparison:tap(Key::Space);break;
    case Screen::Discover:discover.start(*this);break;
    case Screen::Tour:mountains.key(*this,Key::Accept);break;
    case Screen::School:school.key(*this,Key::Accept);break;
    case Screen::Highlights:album.stage(*this);break;
    case Screen::Log:logBrief();break;
    case Screen::Help:openLesson();break;
    case Screen::Stations:
        if(building()){editor.drive(*this);return;}
        station=cursor;
        // The driver can compare a valve or torque cut to bare tire
        // slip on the same road. Cancelling the map discards edits.
        if(applyStation()){
            game.flags^=stationChanges;
            if(!oneDrive())game.setup.road.weather=stationWeather;
            savePreferences();
        }
        launch(Mode::Free,stations[station].loc,flying);
        break;
    case Screen::Events:
        if(showDays){dayRow=cursor;driveDay(false);}
        else{event=cursor;launch(book?Mode::Trials:events[event].mode);}
        break;
    case Screen::Settings:updateSetting(1);break;
    case Screen::Inspect:
        if(tires.active)tires.cutaway=!tires.cutaway;
        else xray=!xray;
        break;
    case Screen::Replay:
        if(experiment.watching()){experiment.returnToTest(*this);return;}
        if(game.retry){notify("Keep this drive in Pause before taking over a replay");return;}
        if(game.blind()){notify("Reveal the comparison first");return;}
        if(shelf.watching()){
            game.inheritRecords(*shelf.parked);
            album.watching=false;
            shelf.parked.reset();station=stationIndex(game.loc);
        }
        game.resumeFromHere();
        if(game.reviewing){noticeLeft=game.noticeTime;return;}
        album.enteredDrive(*this);disqualify(game);resetFrame();enter(Screen::Drive);break;
    case Screen::Result:
        if(game.onDay()){
            auto action=dayAction(cursor);
            switch(action){
            case Choice::Advance:case Choice::Service:
                if(game.nextStage(action==Choice::Service)){driveStart();noticeLeft=game.noticeTime;}
                else notify("Could not start the next test. Retry this stage.");
                break;
            case Choice::Retry:tap(Key::Reset);break;
            case Choice::Watch:tap(Key::Replay);break;
            case Choice::Free:disqualify(game);enter(Screen::Drive);break;
            case Choice::Again:dayRow=game.day.id;driveDay(true);break;
            case Choice::Calendar:enter(Screen::Events);break;
            }
        }else if(game.mode==Mode::Lap){
            if(cursor==0)tap(Key::Reset);
            else if(cursor==1)tap(Key::Replay);
            else if(cursor==2&&!game.drill){
                if(game.practice(lapSelection))driveStart();
                else notify("Start unavailable. Choose a gate you reached in this recording.");
            }else if(cursor==rowCount()-1){
                if(game.drill)leaveSection();
                else enter(Screen::Events);
            }else{disqualify(game);enter(Screen::Drive);}
        }else if(game.mode==Mode::Trials){
            if(cursor==0)tap(Key::Reset);
            if(cursor==1){
                int id=(game.attempt.selected+1)%series::count;
                book=1+id/series::perPage;event=id%series::perPage;
                launch(Mode::Trials);
            }
            if(cursor==2)tap(Key::Replay);
            if(cursor==3){disqualify(game);enter(Screen::Drive);}
            if(cursor==4)enter(Screen::Events);
        }else if(game.mode==Mode::Compare){
            if(cursor==0){game.swapTrial();resetFrame();enter(Screen::Drive);}
            if(cursor==1)tap(game.blind()?Key::Reveal:Key::Telemetry);
            if(cursor==2)tap(Key::Replay);
            if(cursor==3)tap(Key::Inspect);
            if(cursor==4)enter(Screen::Events);
        }else{
            if(cursor==0)tap(Key::Reset);
            if(cursor==1)tap(Key::Replay);
            if(cursor==2){disqualify(game);enter(Screen::Drive);}
            if(cursor==3)enter(Screen::Events);
        }
        break;
    default:break;
    }
}
void Pilot::paint(int i){config.paint=wrapI(i,finishCount);savePreferences();}
void Pilot::setupPage(int tab){
    testStand.reset();rollingRoad.reset();workshop.open=false;feel.clear();listen.reset();cursor=0;calibrating=false;fullPreview=false;page=wrapI(tab,tabs);
}
void Pilot::chooseStation(int id){
    id=clamp(id,0,stationCount-1);
    int &last=area()==0?lastFull:area()==1?lastQuarry:area()==2?lastApron:area()==3?lastLoop:area()==6?lastNorth:lastWorks;
    if(station!=buildFirst)last=station;
    if(id>=apronFirst&&station<apronFirst){beforeApron=flying;flying=true;}
    if(id<apronFirst&&station>=apronFirst)flying=beforeApron;
    if(id<northFirst)passBook=false;
    if(id>=northFirst){
        if(station<northFirst)flying=false;
    }else if(id>=apronFirst&&id!=station&&(id>=loopFirst||area()>=3))
        flying=stations[id].loc!=Location::FullStop;
    station=id;
    if(screen==Screen::Stations)cursor=station;
}
void Pilot::adjustEntry(int delta){
    if(fixedStart())return;
    int kmh=flying?(entrySpeed()?entrySpeed():int(std::round(start(stations[station].loc).flying*3.6))):0;
    customSpeed=clamp(kmh+delta,0,200);speedStation=station;flying=customSpeed>0;
}
void Pilot::selectSection(int gate,int width){
    if(screen!=Screen::Result||game.mode!=Mode::Lap)return;
    if(game.drill){marker=clamp(gate,0,100);return;}
    if(width!=1&&width!=4&&width!=8)return;
    circuit::Section selection{clamp(gate,0,23)/width*width,width};
    if(!selection.valid())return;
    lapSelection=selection;
    cursor=2;
}
void Pilot::leaveSection(){
    if(!game.returnToLap())return;
    resetFrame();
    enter(Screen::Result,2);
}
void Pilot::change(int d){
    if(screen==Screen::Result&&game.mode==Mode::Lap){
        if(game.drill)marker=clamp(marker+d*2,0,100);
        else selectSection(wrapI(lapSelection.first+d*lapSelection.width,24),lapSelection.width);
        return;
    }
    if(screen==Screen::Home)paint(config.paint+d);
    if(screen==Screen::Settings)updateSetting(d);
    if(building())editor.change(d);
    else if(screen==Screen::Stations)adjustEntry(d*5);
    if(screen==Screen::Events){
        if(showDays)cursor=dayRow=wrapI(dayRow+d,days::count);
        else book=wrapI(book+d,1+series::pages);
    }
}
std::pair<string,string> Pilot::setting(int i)const{
    auto& s=game.setup;auto& r=game.response;
    if(page==0){
        switch(i){
        case 0:return {"Paint",finishes[config.paint].name};
        case 1:return {"Cold tire pressure",fmt("%.0f kPa",s.coldKPa)};
        case 2:return {"Battery charge",fmt("%.0f%%",s.initialSOC*100)};
        case 3:return {"Battery temperature",fmt("%.0f °C",s.packC)};
        case 4:return {"Front passenger",fmt("%.0f kg",s.load.passenger)};
        case 5:return {"Trunk ballast",fmt("%.0f kg",s.load.ballast)};
        case 6:return {"Air and pavement",fmt("%.0f °C",s.road.air)};
        case 7:return {"North wind component",fmt("%+.0f m/s",s.road.wind.y)};
        case WeatherRow:return {"Weather",weather::name(s.road.weather)};
        case TreadRow:return {"Tread depth",fmt("%.1f mm",s.load.tenths()*.1)};
        case TireRow:return {"Tire set",Experiment::value(variation::Fitment,s.load.tires.index())};
        case SuspensionRow:return {"Suspension",s.load.kit.tune().name};
        case TrimRow:return {"Height trim",s.load.kit.trim?fmt("%+d mm",int(s.load.kit.trim)):"0 mm"};
        }
    }
    if(page==1){
        if(i==MotorsRow)return {"Drive motors",DriveKit::name(s.load.drive.motors())};
        if(i==ClutchRow)return {"Limited slip",DriveKit::name(s.load.drive.clutches())};
        if(i==StockRow)return {"Restore stock settings","Reset"};
        bool on=game.flags&aids[i];
        return {assistName[i],i==4?(on?"Coast":"Regenerate"):i==5?(on?"Chill":"Standard"):yes(i==6?on:!on)};
    }
    if(page==2){
        switch(i){
        case 0:return {"Input filter",game.flags&Controls::Raw?"Direct":"Shaped"};
        case 1:return {"Soften center at speed",yes(r.speedSteer&&!(game.flags&Controls::Raw))};
        case 2:return {"Center sensitivity",fmt("%.0f%%",game.flags&Controls::Raw?100.:100*r.sensitivity)};
        case 3:return {"Stick dead zone",fmt("%.1f%%",100*r.deadzone)};
        case 4:return {"Pedal dead zone",fmt("%.1f%%",100*r.triggerFloor)};
        case 5:return {"Steam Controller axes",std::array{"Centered","Raw 16-bit","macOS"}[config.steamAxes]};
        case 6:return {"Calibrate axes",calibrating?"Finish":"Begin"};
        case 7:return {"Reset input settings","Reset"};
        }
    }
    if(page==3){
        static_assert(touch::Groups==8);
        int value=config.tactile.percent[i];
        return {touch::labels[i],value?fmt("%d%%",value):"Off"};
    }
    auto& video=config.video;
    if(page==6){
        auto& q=video.quality;
        switch(i){
        case 0:return {"Quality preset",levelNames[video.preset()]};
        case 1:return {"Render scale",fmt("%d%%",q.scale)};
        case 2:return {"Anti-aliasing",sampleNames[q.aa]};
        case 3:return {"Shadows",levelNames[q.shadows]};
        case 4:return {"Reflections",levelNames[q.reflections]};
        case 5:return {"Scenery distance",levelNames[q.scenery]};
        case 6:return {"Lighting",lightNames[video.light]};
        case 7:return {"Exposure",fmt("%+.2f EV",video.ev*.25)};
        case 8:return {"Dynamic resolution",video.adaptive?fmt("%d–%d%%",video.floorScale(),q.scale):"Off"};
        }
    }
    if(page==7){
        switch(i){
        case 0:return {"Window mode",video.full?"Full screen":"Windowed"};
        case 1:return {"Output limit",std::array{"1.4 MP","2.1 MP","3.7 MP","Native"}[video.resolution]};
        case 2:return {"Frame rate target",fmt("%d fps",video.fps())};
        case 3:return {"Bloom",std::array{"Off","Subtle","Medium","Strong"}[video.bloom]};
        case 4:return {"Sharpening",fmt("%d%%",video.sharpness)};
        case 5:return {"Vignette",std::array{"Off","Subtle","Medium"}[video.vignette]};
        case 6:return {"Performance overlay",std::array{"Off","Frame rate","Detailed"}[video.monitor]};
        case 7:return {"Driving HUD scale",fmt("%d%%",video.hud)};
        case 8:return {"Frame pacing",video.timed?"Timed":"Immediate"};
        }
    }
    if(page==5){
        auto& m=config.mixer;
        if(!i)return {"Master volume",config.mute?"Muted":fmt("%d%%",config.volume)};
        if(i==6)return {"Dynamic range",m.night?"Night":"Full"};
        if(i==7)return {"Output",std::array{"Mono","Narrow","Stereo"}[m.width]};
        auto gain=m.level[i-1];
        return {std::array{"Tire slip & ABS","Road & water","Motors & reverse","Wind","Impacts & panels"}[i-1],
                gain?fmt("%d%%",int(gain)):"Off"};
    }
    if(page==4){
        switch(i){
        case 0:return {"Chase distance",fmt("%d%%",config.distance)};
        case 1:return {"Cockpit movement",config.movement?fmt("%d%%",config.movement):"Off"};
        case 2:return {"Camera",viewName(config.view)};
        case 3:return {"Field of view",fmt("%.0f%%",100*config.zoom)};
        case 4:return {"Head stabilization",yes(config.stabilize)};
        case 5:return {"Mirrors & reverse camera",yes(config.mirror)};
        case 6:return {"Personal ghost",yes(config.ghost)};
        case 7:return {"Open recordings folder","Show"};
        case 8:return {"Gold guide",std::array{"Off","Line","Line & pedals"}[config.goldGuide]};
        case 9:return {"Mountain notes",pace::names[int(config.mountainNotes)]};
        }
    }
    return {};
}
void Pilot::applySetup(const Setup& before){
    auto& g=game;
    if(fixedCar()){changed=true;return;}
    // A course may supply its own suspension, weather, obstacles and
    // launch. Only the settings the player actually edited should move.
    if(g.mode==Mode::Trials){
        const auto& goal=g.attempt.goal();
        g.run.adjust(g.car,goal.prepare(before),goal.prepare(g.setup));
        changed=(goal.sky!=Weather::Count&&g.setup.road.weather!=goal.sky)||
                (goal.worn>=0&&g.setup.load.worn!=goal.worn);
    }else{
        g.run.adjust(g.car,before,g.setup);
        if(before.road.weather!=g.setup.road.weather)g.runWeather=Weather::Count;
        if(before.load.kit!=g.setup.load.kit&&g.loopKit)g.loopKit=g.car.spec.load.kit;
        changed=false;
    }
    previous=sample(g.car);
}
void Pilot::updateSetting(int d){
    if(feel.check.open())feel.clear();
    auto& s=game.setup;auto& r=game.response;
    if(page==0){
        const auto before=s;
        if(cursor==0)paint(config.paint+d);
        if(cursor==1)s.coldKPa=clamp(s.coldKPa+d*5,175.,360.);
        if(cursor==2)s.initialSOC=clamp(s.initialSOC+d*.05,0.,1.);
        if(cursor==3)s.packC=clamp(s.packC+d*5,-20.,55.);
        if(cursor==4)s.load.passenger=clamp(s.load.passenger+d*5,0.,120.);
        if(cursor==5)s.load.ballast=clamp(s.load.ballast+d*10,0.,180.);
        if(cursor==6)s.road.pavement=s.road.air=clamp(s.road.air+d*5,-20.,45.);
        if(cursor==7)s.road.wind.y=clamp(s.road.wind.y+d*2,-20.,20.);
        auto& kit=s.load.kit;
        if(cursor==WeatherRow)s.road.weather=Weather(wrapI(int(s.road.weather)+d,int(Weather::Count)));
        if(cursor==TreadRow)s.load.worn=uint8_t(clamp(int(s.load.worn)-d*5,0,65));
        if(cursor==TireRow)s.load.tires=TireSet::all(Compound(wrapI(int(s.load.tires.front)+d,TireSet::count)));
        if(cursor==SuspensionRow)kit.type=Package(wrapI(int(kit.type)+d,int(Package::Count)));
        if(cursor==TrimRow)kit.trim=int8_t(clamp(int(kit.trim)+d*5,-20,20));
        if(s!=before)applySetup(before);
    }else if(page==1){
        if(drivetrainRow()){
            const auto before=s;
            auto& kit=game.setup.load.drive;
            if(cursor==MotorsRow)kit.set(Motors(wrapI(int(kit.motors())+d,int(Motors::Count))));
            else kit.set(Clutches(wrapI(int(kit.clutches())+d,int(Clutches::Count))));
            applySetup(before);
        }else if(cursor==StockRow){
            game.flags&=Controls::Raw;s=Setup{};
            const auto before=game.car.spec;
            applySetup(before);notify("Stock setup restored");
        }
        else game.flags^=aids[cursor];
    }else if(page==2){
        if(cursor==0)game.flags^=Controls::Raw;
        if(cursor==1){r.speedSteer=(game.flags&Controls::Raw)||!r.speedSteer;game.flags&=~Controls::Raw;}
        if(cursor==2){
            if(game.flags&Controls::Raw)r.sensitivity=1.;
            game.flags&=~Controls::Raw;r.sensitivity=clamp(r.sensitivity+d*.05,.2,2.);
        }
        if(cursor==3)r.deadzone=clamp(r.deadzone+d*.005,0.,.4);
        if(cursor==4)r.triggerFloor=clamp(r.triggerFloor+d*.005,0.,.35);
        if(cursor==5){config.steamAxes=wrapI(config.steamAxes+d,3);calibrating=false;}
        if(cursor==6){
            if(!gamepad&&!wheel){notify("Connect a gamepad or racing wheel");return;}
            if(calibrating){
                if(axisLo>-.3||axisHi<.3||gasPeak<=.5||brakePeak<=.5||abs(device.steer)>.2){
                    notify("Use both steering limits and pedals, then center");return;
                }
                r.axisMin=axisLo;r.axisCenter=device.steer;r.axisMax=axisHi;
                r.triggerMax=gasPeak;r.brakeMax=brakePeak;calibrating=false;notify("Axis calibration saved");
            }else {calibrating=true;axisLo=axisHi=gasPeak=brakePeak=0;}
        }
        if(cursor==7){r=Response{};game.flags|=Controls::Raw;config.steamAxes=0;calibrating=false;notify("Input settings restored");}
    }else if(page==3){
        if(cursor<touch::Groups){
            int& value=config.tactile.percent[cursor];
            value=clamp(value+d*5,0,150);
            config.vibrate=config.tactile.percent[touch::Master]>0;
            if(!config.vibrate)feel.clear();
        }
    }else if(page>=6){
        config.video.adjust(page,cursor,d);
    }else if(page==5){
        auto& m=config.mixer;
        if(cursor==0){config.volume=clamp(config.volume+d*5,0,100);config.mute=false;}
        else if(cursor==6)m.night=!m.night;
        else if(cursor==7)m.width=uint8_t(wrapI(m.width+d,3));
        else m.level[cursor-1]=uint8_t(clamp(int(m.level[cursor-1])+d*5,0,125));
    }else{
        if(cursor==0){config.distance=clamp(config.distance+d*5,75,150);rig.zoom=1.;}
        if(cursor==1)config.movement=clamp(config.movement+d*10,0,100);
        if(cursor==2){config.view=wrapI(config.view+d,5);rig.reset();}
        if(cursor==3)config.zoom=clamp(config.zoom+d*.05,.75,1.35);
        if(cursor==4)config.stabilize=!config.stabilize;
        if(cursor==5)config.mirror=!config.mirror;
        if(cursor==6)game.ghostOn=config.ghost=!config.ghost;
        if(cursor==7)openFolder=true;
        if(cursor==8)config.goldGuide=wrapI(config.goldGuide+d,3);
        if(cursor==9)config.mountainNotes=pace::Mode(wrapI(int(config.mountainNotes)+d,int(pace::Mode::Count)));
    }
}

void Pilot::seek(int k){
    feel.clear();acoustics.clear();
    game.playing=false;
    // Use the state already on screen for small forward scrubs. Reverse
    // seeks still rebuild from an unmodified recording checkpoint.
    if(game.reviewing&&k>game.playHead&&k<=game.run.size()&&k-game.playHead<=25){
        while(game.playHead<k)game.run.play(game.replay,game.playHead++);
    }else game.seek(k);
    if(paired())experiment.sync(game.playHead);
    accumulator=0;previous=sample(game.shown());rig.cut=true;
}
void Pilot::key(Key k,bool down,bool repeat){
    if(k==Key::None||k==Key::Count)return;
    held[int(k)]=down;
    if(!down){if(k==Key::Rear)rig.rear=false;return;}
    bool arrow=k==Key::Up||k==Key::Down||k==Key::Left||k==Key::Right;
    if(repeat&&!arrow&&k!=Key::FrameBack&&k!=Key::FrameNext&&
       !((testStand||curbStation()||canAim()||lineMenu()||tracksMenu())&&(k==Key::A||k==Key::D))&&
       !(screen==Screen::Lab&&(k==Key::A||k==Key::D||k==Key::Save||k==Key::Load)))return;
    if(quitPrompt){
        if(!repeat&&k==Key::Accept)quit=true;
        if(k==Key::Back){quitPrompt=false;hits.clear();lastMenu=-1;}
        return;
    }
    if(screen==Screen::Tour&&k!=Key::Shot&&k!=Key::Mute){mountains.key(*this,k);return;}
    if(k==Key::Ghost&&(screen==Screen::Home||screen==Screen::Pause)){
        if(!shelf.busy())mountains.open(*this);
        return;
    }
    if(screen==Screen::Discover&&k!=Key::Shot&&k!=Key::Mute){discover.key(*this,k);return;}
    if(k==Key::Strip&&(screen==Screen::Home||screen==Screen::Pause)){
        if(!shelf.busy())discover.open(*this);
        return;
    }
    if(rollingRoad&&k!=Key::Shot&&k!=Key::Mute){
        if(k==Key::Back||k==Key::Options)back();
        else rollingRoad->key(*this,k);
        return;
    }
    if(screen==Screen::School&&k!=Key::Shot&&k!=Key::Mute){school.key(*this,k);return;}
    if(navigator.planning){navigator.key(*this,k);return;}
    if(k==Key::Options&&navigator.available(*this)){navigator.open(*this);return;}
    if(bindings.open){bindings.change(*this,k);return;}
    if(picker.active()&&k!=Key::Shot&&k!=Key::Mute){picker.key(*this,k);return;}
    if(screen==Screen::Highlights&&k!=Key::Shot&&k!=Key::Mute){album.key(*this,k);return;}
    if(screen==Screen::Coach&&k!=Key::Shot&&k!=Key::Mute){lesson.key(*this,k);return;}
    if(screen==Screen::Photo){photo.key(*this,k);return;}
    if(k==Key::Photo){photo.open(*this);return;}
    if(shelf.opening()){
        if(k==Key::Back){
            if(shelf.resumeAfterSave)shelf.resumeAfterSave=false;
            else shelf.job->progress.cancel=true;
        }
        return;
    }
    if(shelf.busy()&&shelf.job->exportFile()&&k==Key::Export&&screen!=Screen::Lab){
        shelf.job->progress.cancel=true;return;
    }
    if(passMenu()&&(k==Key::Reverse||(k==Key::Back&&passBook))){
        passBook=!passBook;hits.clear();lastMenu=-1;return;
    }
    if(k==Key::Reverse&&GoldView::event(*this)>=0){lesson.open(*this);return;}
    if(k==Key::Rewind){picker.open(*this);return;}
    if(k==Key::KeepDrive){
        if(screen==Screen::Pause&&game.retry&&!shelf.busy()){
            if(game.match.staged){notify("Start your practice run first");return;}
            game.keepDrive();
            if(game.canRepeatBed())editor.readTracks(game);
            cursor=0;noticeLeft=game.noticeTime;
        }
        return;
    }
    if(tracksMenu()){
        if(k==Key::A||k==Key::D){editor.moveLine(*this,k==Key::A?1:-1);return;}
        if(k==Key::W||k==Key::S){editor.moveLine(*this,k==Key::W?2:-2);return;}
        if(k==Key::FrameBack||k==Key::FrameNext){editor.moveLine(*this,k==Key::FrameNext?4:-4);return;}
    }
    if(workshop.open&&k!=Key::Shot&&k!=Key::Mute){workshop.key(*this,k);return;}
    if(testStand&&k!=Key::Shot&&k!=Key::Mute){standKey(k);return;}
    if(screen==Screen::Repeat&&k!=Key::Shot&&k!=Key::Mute){experiment.key(*this,k);return;}
    if(screen==Screen::Replay&&k==Key::W){experiment.open(*this);return;}
    if(experiment.watching()&&k==Key::Ghost){
        experiment.cycle(*this);return;
    }
    if(screen==Screen::Library&&k!=Key::Shot){libraryKey(k);return;}
    if(k==Key::Library){openDrives();return;}
    if(k==Key::Shot){requestShot=true;return;}
    if(k==Key::Mute){config.mute=!config.mute;listen.reset();savePreferences();notify(config.mute?"Muted":"Sound on",1.3);return;}
    if(k==Key::Back){back();return;}
    if(k==Key::Highlights&&screen==Screen::Drive)enter(Screen::Pause);
    if((k==Key::Nine||k==Key::Highlights)&&(screen==Screen::Home||screen==Screen::Pause||screen==Screen::Log)){
        album.open(*this);return;
    }
    if(screen==Screen::Log){logKey(k);return;}
    if(screen==Screen::Inspect&&!game.blind()){
        if(k==Key::Reset){tires.toggle(*this);return;}
        if(tires.active&&arrow){tires.change(k==Key::Right||k==Key::Down?1:-1);return;}
    }
    if(tires.active&&(screen==Screen::Drive||screen==Screen::Replay)&&
       (k==Key::Telemetry||k==Key::Camera||(k>=Key::One&&k<=Key::Five))&&
       !monitor&&(screen!=Screen::Replay||(!plot.open&&!experiment.watching()))){
        tires.toggle(*this);
        if(k==Key::Telemetry||k==Key::Camera)return;
    }
    if(k==Key::Build&&screen==Screen::Drive)enter(Screen::Pause);
    if(k==Key::Build||((screen==Screen::Home||screen==Screen::Pause)&&k==Key::Eight)){
        if(screen==Screen::Stations||screen==Screen::Home||screen==Screen::Pause){
            chooseStation(buildFirst);
            if(screen!=Screen::Stations)enter(Screen::Stations);
        }
        return;
    }
    if(building()&&editor.handle(*this,k))return;
    if(k==Key::Log&&screen==Screen::Drive)enter(Screen::Pause);
    if((k==Key::Seven||k==Key::Log)&&(screen==Screen::Home||screen==Screen::Pause)){openLog();return;}
    if(k==Key::About){
        if(screen==Screen::Home||screen==Screen::Drive||screen==Screen::Pause)enter(Screen::Help);
        if(screen==Screen::Help)guidePage=guide::credits;
        return;
    }
    if(screen==Screen::Help){
        if(guide::preview(*this)&&(k==Key::W||k==Key::Reset)){experiment.fromGuide(*this);return;}
        if(guide::preview(*this)&&k==Key::Space){guide::play(*this,0.);examplePaused=!examplePaused;return;}
        if(k==Key::Telemetry||k==Key::Strip||k==Key::PaintMinus||k==Key::PaintPlus||k==Key::Left||k==Key::Right){
            guidePage=wrapI(guidePage+(k==Key::Left||k==Key::PaintMinus?-1:1),guide::pages);
            return;
        }
        if(guidePage==guide::credits&&(k==Key::Accept||k==Key::FileLocation)){
            openFolder=true;return;
        }
    }
    if(screen==Screen::Settings&&page==3){
        using Phase=touch::GripResult::Phase;
        if(k==Key::Map&&feel.check.open()){feel.clear();return;}
        if(k==Key::Map&&feel.sensor&&feel.test<0.&&feel.trial.side<0){
            // Opening the instructions cannot play a pulse.
            feel.clear();feel.check.phase=Phase::Ready;return;
        }
        if(feel.check.open()&&k==Key::Space){
            if(feel.check.running()){
                feel.clear();feel.check.phase=Phase::Ready;return;
            }
            if(!feel.sensor){notify("Connect the Steam Controller Puck");return;}
            if(!config.vibrate||config.tactile.triggerGain()*touch::GripCheck::strength<.04){
                notify("Raise strength and trigger feedback first");return;
            }
            if(device.power>.06||device.brake>.06){notify("Release both triggers first");return;}
            feel.clear();
            noticeLeft=0.;
            feel.check.phase=Phase::Running;feel.check.session=feel.epoch;
            return;
        }
        if(feel.check.open()&&k==Key::Accept)return;
        if(feel.check.running()&&k==Key::Camera)return;
    }
    if(screen==Screen::Drive){
        if(k==Key::Zero){toggleMonitor();return;}
        if(monitor&&k==Key::Accept){
            config.tactile.crisp=!config.tactile.crisp;
            savePreferences();
            return;
        }
        if(monitor&&(k==Key::Telemetry||k==Key::Strip||k==Key::Overlay))toggleMonitor();
    }
    if(screen==Screen::Replay){
        if(paired()&&(k==Key::Camera||(k>=Key::One&&k<=Key::Five))){
            experiment.split=false;game.ghostOn=true;rig.cut=true;
        }
        if(k==Key::Strip){
            if(game.blind()){notify("Reveal A and B to see the graphs");return;}
            plot.open=!plot.open;plot.dirty=true;hideHUD=false;scrub=false;
            return;
        }
        if(plot.open&&!hideHUD){
            if(k==Key::Camera){plot.inspect=!plot.inspect;return;}
            if(k>=Key::One&&k<=Key::Five)plot.inspect=false;
            if(k==Key::PaintPlus||k==Key::PaintMinus){plot.next(k==Key::PaintPlus?1:-1,game);return;}
            if(k==Key::Reverse){plot.prepare(plot.primary(game),game.playHead);seek(plot.peak);return;}
            if(k==Key::Reset){plot.stepFocus(1);return;}
            if(k==Key::Rear){held[int(k)]=false;plot.enlarge(game.run.size());return;}
            if(k==Key::Telemetry||k==Key::Options){
                if(plot.pin<0){plot.pin=game.playHead;game.playing=false;}
                else plot.pin=-1;
                return;
            }
            if(k==Key::Export){
                plot.prepare(plot.primary(game),game.playHead);
                transfer(FileAction::Graph);
                return;
            }
        }
    }
    if(k==Key::Accept){accept();return;}
    if(screen==Screen::Lab){labKey(k);return;}
    if(k==Key::Strip)k=Key::Telemetry;
    if(k==Key::Reveal&&(screen==Screen::Home||screen==Screen::Studio||(!game.blind()&&
        (screen==Screen::Drive||screen==Screen::Pause||screen==Screen::Inspect||screen==Screen::Replay||screen==Screen::Result)))){
        enter(Screen::Lab);return;
    }
    if(screen==Screen::Comparison){
        auto& study=*game.study;
        if(k==Key::Telemetry||k==Key::Reveal)back();
        else if(k==Key::Space){
            if(study.index==study.right().end())study.seek(0);
            study.playing=!study.playing;
        }else if((k>=Key::One&&k<=Key::Four)||k==Key::Up||k==Key::Down){
            study.select(k==Key::Up||k==Key::Down?wrapI(study.stage+(k==Key::Down?1:-1),4):int(k)-int(Key::One));
            study.ghost=study.stage==Comparison::AsRun||study.stage==Comparison::Matched;
            rig.orbit=rig.incline=0;rig.inspectZoom=1;
        }else if(k==Key::Left||k==Key::Right||k==Key::FrameBack||k==Key::FrameNext){
            study.playing=false;
            int d=(k==Key::Left||k==Key::FrameBack)?-1:1;
            study.seek(study.index+d*(k==Key::Left||k==Key::Right?25:1));
        }else if(k==Key::Ghost)study.ghost=!study.ghost;
        else if(k==Key::Reset)study.select(study.stage);
        return;
    }
    if(screen==Screen::Result&&game.mode==Mode::Compare){
        if(game.blind()&&compareMask==3&&(k==Key::A||k==Key::Park)){
            game.guess=k==Key::A?0:1;game.revealComparison();noticeLeft=0;return;
        }
        if(!game.blind()&&k==Key::Telemetry){enter(Screen::Comparison);return;}
    }
    if(screen==Screen::Home&&k==Key::Inspect){enter(Screen::Studio);return;}
    if(screen==Screen::Studio){
        if(k==Key::Inspect){back();return;}
        if(k==Key::W){launch();return;}
        if(k==Key::Overlay)rig.clean=!rig.clean;
        if(k==Key::PaintPlus||k==Key::PaintMinus)paint(config.paint+(k==Key::PaintPlus?1:-1));
        if(k>=Key::One&&k<=Key::Nine){
            int view=int(k)-int(Key::One);
            if(view==rig.showcase&&view>=7)rig.collapsed=!rig.collapsed;
            else rig.preset(view);
        }
        if(k==Key::Camera||k==Key::Left||k==Key::Right)rig.preset(wrapI(rig.showcase+(k==Key::Left?-1:1),9));
        if(k==Key::Space)rig.lights=!rig.lights;
        if(k==Key::Up||k==Key::Down)scroll(k==Key::Up?1.8:-1.8);
        if(k==Key::Reset)rig.preset(rig.showcase);
        return;
    }
    if(screen==Screen::Settings){
        if(page==2&&k==Key::Space){bindings.show(*this);return;}
        if(drivetrainRow()&&k==Key::Reset){
            rollingRoad=std::make_unique<PowerBench>(*this);return;
        }
        if(drivetrainRow()&&k==Key::Space){experiment.fromDriveline(*this);return;}
        if(waterRow()&&k==Key::Space){experiment.fromWeather(*this);return;}
        if(tireRow()&&k==Key::Space){workshop.open=true;hits.clear();return;}
        if(kitRow()&&k==Key::Space){testStand=std::make_unique<Linkage>();hits.clear();return;}
        if(soundPage()&&k==Key::Space){
            if(listen)listen.reset();
            else if(config.mute||config.volume<=0)notify("Turn up Master volume to listen");
            else listen=std::make_unique<audio::Audition>(audio::Audition::choice[cursor]);
            return;
        }
        if(soundPage()&&k==Key::Reset){
            config.mixer={};notify("Sound mix restored   /   Master volume kept");return;
        }
        if(picture()&&k==Key::Space){
            fullPreview=!fullPreview;return;
        }
        if(picture()&&k==Key::Reset){
            if(page==6){
                config.video.quality={};config.video.light=config.video.ev=config.video.adaptive=0;
                notify("Graphics restored");
            }else{
                auto old=config.video;
                config.video={};config.video.quality=old.quality;
                config.video.light=old.light;config.video.ev=old.ev;
                config.video.adaptive=old.adaptive;
                notify("Display restored");
            }
            return;
        }
        if(k==Key::Help){setupPage(3);return;}
        if(k==Key::Map&&page==3&&feel.trial.side>=0){
            // Opening a practice area should never discard a drive.
            // The same map as a normal start still requires selection.
            TrialReturn restore{cursor,station,flying};
            auto parent=origin;
            bool ice=feel.trial.side==1;
            station=stationIndex(ice?Location::Ice:feel.trial.tires?Location::Pad:Location::Wet);
            flying=!ice;
            enter(Screen::Stations);origin=parent;trialReturn=restore;
            return;
        }
        if(k==Key::Camera&&page==3){
            config.tactile.crisp=!config.tactile.crisp;
            return;
        }
        if(k==Key::Space&&(page==2||page==3)){
            if(page!=3)setupPage(3);
            bool stop=feel.test>=0;
            feel.clear();
            if(!config.vibrate){notify("Raise strength to test haptics");return;}
            if(!stop)feel.test=0.;
            return;
        }
        if(k==Key::Reset&&page==3){
            config.tactile={};config.vibrate=true;feel.clear();notify("Haptics restored");return;
        }
    }
    if(k==Key::Help){if(screen==Screen::Help)back();else if(screen==Screen::Home||screen==Screen::Pause||screen==Screen::Drive)enter(Screen::Help);return;}
    if(k==Key::Options){if(screen==Screen::Settings)back();else if(screen==Screen::Drive||screen==Screen::Home||screen==Screen::Pause)enter(Screen::Settings);return;}
    if(k==Key::Zero&&passMenu()){
        chooseStation(northFirst+(trailMenu()?0:2));return;
    }
    if(k==Key::Zero&&(screen==Screen::Home||screen==Screen::Pause)){
        if(area()!=6)chooseStation(lastNorth);
        enter(Screen::Stations);return;
    }
    if((k==Key::Three||k==Key::Four||k==Key::Five||k==Key::Six)&&(screen==Screen::Home||screen==Screen::Pause)){
        int dest=int(k)-int(Key::Three)+1;
        if(area()!=dest)chooseStation(areaStart(dest));
        enter(Screen::Stations);return;
    }
    if(screen==Screen::Events&&k==Key::Space){dayMenu(!showDays);return;}
    if(screen==Screen::Events&&showDays&&k==Key::Reset){driveDay(true);return;}
    if(screen==Screen::Events&&(k==Key::Telemetry||k==Key::PaintPlus||k==Key::PaintMinus)){
        change(k==Key::PaintMinus?-1:1);return;
    }
    if(screen==Screen::Stations&&(k==Key::Telemetry||k==Key::PaintPlus||k==Key::PaintMinus)){
        int dest=wrapI(area()+(k==Key::PaintMinus?-1:1),areas);
        chooseStation(areaStart(dest));
        return;
    }
    if(k==Key::Map||k==Key::Events){
        auto dest=k==Key::Map?Screen::Stations:Screen::Events;
        if(screen==dest)back();
        else if(screen==Screen::Drive||screen==Screen::Home||screen==Screen::Pause||screen==Screen::Result)enter(dest);
        return;
    }
    if(screen==Screen::Result&&game.mode==Mode::Lap&&
       (k==Key::PaintPlus||k==Key::PaintMinus||k==Key::Telemetry)){
        int d=k==Key::PaintMinus?-1:1;
        if(game.drill)marker=clamp(marker+d*10,0,100);
        else{
            constexpr int sizes[]={8,4,1};
            int index=lapSelection.width==8?0:lapSelection.width==4?1:2;
            selectSection(lapSelection.first,sizes[wrapI(index+d,3)]);
        }
        return;
    }
    if(k==Key::PaintPlus||k==Key::PaintMinus){
        int d=k==Key::PaintPlus?1:-1;
        if(screen==Screen::Settings)setupPage(page+d);
        else if(screen==Screen::Replay)seek(game.playHead+d*5);
        else if(screen==Screen::Inspect)corner=wrapI(corner+d,4);
        else paint(config.paint+d);
        return;
    }
    if(k==Key::Load&&(screen==Screen::Drive||screen==Screen::Pause||screen==Screen::Home)){
        transfer(FileAction::Resume);return;
    }
    if(screen==Screen::Home&&k==Key::W){launch();return;}
    if(screen==Screen::Stations){
        if(k==Key::W||k==Key::S){
            stationWeather=Weather(wrapI(int(stationWeather)+(k==Key::W?1:-1),int(Weather::Count)));
            return;
        }
        if(k==Key::Space){if(!fixedStart())flying=!flying;customSpeed=0;return;}
        if(packageMenu()&&(k==Key::A||k==Key::D)){
            loopChoice=wrapI(loopChoice+(k==Key::D?1:-1),4);return;
        }
        if(k==Key::Reset){
            flying=!fixedStart()&&!passMenu();customSpeed=0;
            if(packageMenu())loopChoice=0;
            if(curbStation())insertMM=97;
            if(lineMenu())offsetCM[station]=0;
            if(canAim())approachAngles[station-apronFirst]=0;
            return;
        }
        if(lineMenu()&&(k==Key::A||k==Key::D)){
            int cm=selectedCM()+(k==Key::A?1:-1)*approachLine::increment(stations[station].loc);
            offsetCM[station]=approachLine::normalize(stations[station].loc,cm);
            return;
        }
        if(canAim()&&(k==Key::A||k==Key::D)){
            auto& angle=approachAngles[station-apronFirst];
            angle=clamp(angle+(k==Key::D?-1:1),-apron::angleMax,apron::angleMax);
            return;
        }
        if(curbStation()&&(k==Key::A||k==Key::D)){
            insertMM=curbStep(insertMM,k==Key::D?1:-1);
            return;
        }
        if(k==Key::FrameBack||k==Key::FrameNext){adjustEntry(k==Key::FrameBack?-1:1);return;}
    }
    if(screen==Screen::Stations&&(k==Key::One||k==Key::Two)){
        stationChanges^=k==Key::One?Controls::NoABS:Controls::NoTC;
        return;
    }
    if(screen==Screen::Settings&&k==Key::Telemetry){setupPage(page+1);return;}
    if(rowCount()&&arrow){
        if(k==Key::Up||k==Key::Down){
            cursor=wrapI(cursor+(k==Key::Down?1:-1),rowCount());
            if(screen==Screen::Stations)chooseStation(cursor);
            if(screen==Screen::Events){if(showDays)dayRow=cursor;else event=cursor;}
        }else change(k==Key::Right?1:-1);
        return;
    }
    if(screen==Screen::Home||screen==Screen::Stations||screen==Screen::Events||screen==Screen::Settings||screen==Screen::Help)return;
    if(k==Key::Reveal&&game.mode==Mode::Compare){
        game.revealComparison();noticeLeft=screen==Screen::Result?0:game.noticeTime;return;
    }
    if(k==Key::Inspect){
        if(screen==Screen::Inspect)back();
        else if(!game.blind())enter(Screen::Inspect);
        else notify("Reveal A and B to inspect");
        return;
    }
    if(k==Key::Overlay){hideHUD=!hideHUD;return;}
    if(k==Key::Save||k==Key::Export){
        if(game.blind()){notify("Reveal A and B first");return;}
        transfer(k==Key::Save?FileAction::Save:FileAction::Table);return;
    }
    if(screen==Screen::Inspect){
        if(k==Key::Space||k==Key::Telemetry)accept();
        if(k==Key::One||k==Key::Two||k==Key::Three||k==Key::Four)corner=int(k)-int(Key::One);
        return;
    }
    if(k==Key::Replay){
        if(screen==Screen::Replay)back();
        else{
            if(game.blind()){notify("Reveal A and B to review");return;}
            game.review(true);if(game.reviewing)enter(Screen::Replay);else noticeLeft=game.noticeTime;
        }
        return;
    }
    if(k==Key::Ghost&&!game.blind()){game.ghostOn=config.ghost=!game.ghostOn;savePreferences();notify(game.ghostOn?"Ghost on":"Ghost off");return;}
    if(k==Key::Telemetry){
        if(game.blind()){notify("Reveal A and B to see telemetry");return;}
        bool field=game.shown().spec.road.weather==Weather::Downpour||
                   game.loc>=Location::Elk||course::quarry.contains(game.car.frame().p);
        if(game.launchCM)diagnostics=std::array{5,2,3,0,1,4}[diagnostics];
        else if(field&&!diagnostics)diagnostics=4;
        else if(field&&diagnostics==5)diagnostics=1;
        else if(field&&diagnostics==3)diagnostics=0;
        else diagnostics=(diagnostics+1)%6;
        // In the cockpit the physical centre display carries the selected
        // instruments even during an otherwise HUD-free drive.
        if(config.view!=1)hideHUD=false;
        return;
    }
    if(k==Key::Camera||(k>=Key::One&&k<=Key::Five)){
        config.view=k==Key::Camera?wrapI(config.view+1,5):int(k)-int(Key::One);
        rig.reset();rig.orbit=2.65;rig.incline=.23;savePreferences();notify(viewName(config.view),1.1);return;
    }
    if(k==Key::Rear){rig.rear=true;return;}
    if(screen==Screen::Replay){
        if(k==Key::Space){
            if(game.playHead==game.run.size())seek(0);
            game.playing=!game.playing;
        }
        if(k==Key::Left||k==Key::Right){
            int step=plot.open&&!hideHUD?plot.seekStep():250;
            seek(game.playHead+(k==Key::Left?-step:step));
        }
        if(k==Key::FrameBack||k==Key::FrameNext)seek(game.playHead+(k==Key::FrameBack?-1:1));
        if(k==Key::Up||k==Key::Faster||k==Key::Down||k==Key::Slower)
            game.playback=clamp(game.playback*(k==Key::Up||k==Key::Faster?2.:.5),.0625,2.);
        return;
    }
    if(k==Key::Reset&&school.racing()){
        school.series={};school.launch(*this,school.index);return;
    }
    if(k==Key::Reset){album.book.finish(game);game.reset();album.enteredDrive(*this,true);resetFrame();enter(Screen::Drive);noticeLeft=game.noticeTime;changed=false;return;}
    if(screen==Screen::Result)return;
    if(k==Key::Service||k==Key::Tow){
        if(game.blind()){notify("Finish the comparison first");return;}
        if(k==Key::Service){
            if(norm(game.car.state.v)>1){notify("Stop before servicing the car");return;}
            album.book.finish(game);game.repair();
        }else{album.book.finish(game);game.tow();}
        album.enteredDrive(*this,k==Key::Service);
        disqualify(game);station=stationIndex(game.loc);resetFrame();enter(Screen::Drive);noticeLeft=game.noticeTime;return;
    }
    if(screen!=Screen::Drive)return;
    if(!repeat){
        if((k>=Key::Six&&k<=Key::Nine)||k==Key::Slower||k==Key::Faster){
            if(game.mode==Mode::Compare){notify("Finish the comparison first");return;}
            int j=k==Key::Slower?4:k==Key::Faster?5:int(k)-int(Key::Six);
            Panel id=Panel(j+1);
            auto& f=game.car.state.shell.impactFrame;
            auto& p=f.parts[int(id)];
            string name=panelName(id);
            if(p.free)notify(name+" detached");
            else if(p.jammed(id)||(f.waiting&panelBit(id)))notify(name+" damaged");
            else{
                game.flags|=uint32_t(Controls::FrontLeft)<<j;
                notify(name+(p.moving&&!p.closing?" closing":" opening"),1.15);
            }
            return;
        }
        if(k==Key::Lamps)game.flags=(game.flags&~Controls::HighBeam)|Controls::Lamps;
        if(k==Key::Beam)game.flags=(game.flags&~Controls::Lamps)|Controls::HighBeam;
        if(k==Key::Hazards||k==Key::FrameBack||k==Key::FrameNext){
            uint32_t press=k==Key::Hazards?Controls::Hazards:k==Key::FrameBack?Controls::LeftTurn:Controls::RightTurn;
            game.flags=(game.flags&~Controls::Hazards)|press;
        }
    }
    if(k==Key::Reverse||k==Key::Neutral){
        if(game.mode==Mode::Compare){notify("Both cars coast in neutral");return;}
        game.changeGear(k==Key::Neutral?(game.gear?0:1):(game.gear==1?-1:1));noticeLeft=game.noticeTime;
    }
}
void Pilot::mouse(double x,double y,int button){
    pointerX=x;pointerY=y;
    if(screen==Screen::Photo){photo.press(*this,x,y,button);return;}
    if(shelf.opening()){
        if(button)for(auto& h:hits)if(h.kind==Click::KeyAction&&h.index==int(Key::Back)&&h.area.contains(x,y))tap(Key::Back);
        return;
    }
    if(screen==Screen::Lab&&bench.help){
        if(button)bench.help=false;
        return;
    }
    for(int i=int(hits.size())-1;i>=0;i--){
        auto h=hits[i];if(!h.area.contains(x,y))continue;
        if(button==0){
            if((h.kind==Click::Row||h.kind==Click::Select||h.kind==Click::Minus||h.kind==Click::Plus)&&h.index>=0){
                cursor=h.index;
                if(screen==Screen::Stations)chooseStation(cursor);
                if(screen==Screen::Events){if(showDays)dayRow=cursor;else event=cursor;}
            }
            return;
        }
        switch(h.kind){
        case Click::TireOption:if(workshop.open)workshop.select(*this,h.index/3,h.index%3-1);break;
        case Click::Highlight:album.select(*this,h.index);break;
        case Click::Row:row(h.index);break;
        case Click::Minus:case Click::Plus:cursor=h.index;updateSetting(h.kind==Click::Minus?-1:1);break;
        case Click::Prev:change(-1);break;
        case Click::Next:change(1);break;
        case Click::Back:back();break;
        case Click::Paint:paint(h.index);break;
        case Click::Tab:
            if(screen==Screen::Events)book=clamp(h.index,0,series::pages);
            else if(screen==Screen::Log)logSection(h.index);
            else if(screen==Screen::Help)guidePage=clamp(h.index,0,guide::pages-1);
            else setupPage(h.index);
            break;
        case Click::Bind:if(bindings.open)bindings.select(*this,h.index);break;
        case Click::BindTab:if(bindings.open)bindings.switchTab(*this,h.index);break;
        case Click::Section:
            selectSection(h.index%1000,h.index/1000);break;
        case Click::Lane:
            if(building())editor.click(h.index);
            else if(tracksMenu())editor.moveLine(*this,h.index);
            break;
        case Click::Variable:experiment.select(h.index);break;
        case Click::Measure:experiment.tab=h.index;break;
        case Click::Toggle:tap(Key::Space);break;
        case Click::Select:cursor=h.index;if(screen==Screen::Stations)chooseStation(cursor);else if(screen==Screen::Events){if(showDays)dayRow=cursor;else event=cursor;}break;
        case Click::Place:
            chooseStation(h.index);break;
        case Click::Layer:
            bench.layer=h.index;bench.original=false;
            if(bench.bearings()&&bench.probe.joint>=0)measurePanel(bench.probe.id);
            break;
        case Click::Sheet:
            if(screen==Screen::Lab&&bench.ruler.active())bench.ruler.page(SheetView(h.index));
            break;
        case Click::Span:
            if(screen==Screen::Lab&&bench.ruler.active())bench.ruler.selected=h.index;
            break;
        case Click::Footwell:
            if(screen==Screen::Lab&&bench.footwell>=0)bench.footwell=h.index;
            break;
        case Click::Fastener:
            if(screen==Screen::Lab)measureFastener(h.index);
            break;
        case Click::Pickup:
            if(screen==Screen::Lab&&h.index>=3&&h.index<game.lab->clip.signals.count){
                bench.channel=h.index;
                bench.probe={};
                game.lab->playing=false;
            }
            break;
        case Click::Cell:
            if(screen==Screen::Lab&&bench.map.active){
                auto& map=bench.map;
                int next=map.selection==h.index?-1:h.index;
                if(map.pole)map.pick(game.lab->clip.signals.pole,next);
                else map.pick(game.lab->clip.signals.wall,next);
            }
            break;
        case Click::Launch:accept();break;
        case Click::Isolate:
            if(screen==Screen::Replay&&plot.open&&h.index>=0&&h.index<4)plot.focus(h.index);
            break;
        case Click::Seek:{
            scrub=true;double t=sat((x-scrubX)/scrubW);
            if(screen==Screen::Coach){lesson.pick(*this,t);break;}
            if(picker.active()){picker.pick(*this,t);break;}
            if(rollingRoad){rollingRoad->pick(*this,t);break;}
            if(testStand){testStand->seek(t);break;}
            if(screen==Screen::Lab){game.lab->playing=false;game.lab->seek(int(std::round(game.lab->end()*t)));}
            else if(screen==Screen::Comparison){game.study->playing=false;game.study->seek(int(game.study->right().end()*t));}
            else seek(plot.open?plot.tickAt(t):int(game.run.size()*t));
            break;
        }
        case Click::TourCell:if(screen==Screen::Tour)mountains.select(*this,h.index);break;
        case Click::TourTime:
            if(screen==Screen::Tour&&mountains.watch&&mountains.pace){
                mountains.elapsed=sat((x-h.area.x)/h.area.w)*mountains.pace->line.duration;
                mountains.paused=true;
            }
            break;
        case Click::Pick:if(screen==Screen::Discover)discover.select(*this,discover.page,h.index);break;
        case Click::Category:if(screen==Screen::Discover)discover.select(*this,h.index,-1);break;
        case Click::Dyno:if(rollingRoad)rollingRoad->configure(*this,h.index/3,h.index%3-1);break;
        case Click::KeyAction:tap(Key(h.index));break;
        }
        return;
    }
    if(screen==Screen::Lab&&(bench.map.active||bench.ruler.active()||bench.footwell>=0)&&!bench.hidden)return;
    if(button&&(testStand||rollingRoad||screen==Screen::Drive||screen==Screen::Inspect||screen==Screen::Replay||screen==Screen::Studio||screen==Screen::Home||screen==Screen::Comparison||screen==Screen::Lab))rig.drag=true;
    if(button&&screen==Screen::Lab){
        bench.picking=!bench.hidden&&!calculation&&x>325&&y>89&&y<height-206;
        bench.press={x,y};
    }
}
void Pilot::drag(double x,double y,double dx,double dy){
    pointerX=x;pointerY=y;
    if(screen==Screen::Coach){if(scrub)lesson.pick(*this,(x-scrubX)/scrubW);return;}
    if(screen==Screen::Photo){photo.motion(x,y,dx,dy);return;}
    if(rollingRoad){
        if(scrub)rollingRoad->pick(*this,(x-scrubX)/scrubW);
        else if(rig.drag)rollingRoad->orbit(dx*.008,dy*.005);
        return;
    }
    if(scrub&&testStand){testStand->seek((x-scrubX)/scrubW);return;}
    if(scrub&&screen==Screen::Lab){game.lab->seek(int(std::round(game.lab->end()*sat((x-scrubX)/scrubW))));return;}
    if(scrub&&screen==Screen::Comparison){game.study->seek(int(game.study->right().end()*sat((x-scrubX)/scrubW)));return;}
    if(scrub&&picker.active()){picker.pick(*this,(x-scrubX)/scrubW);return;}
    if(scrub&&screen==Screen::Replay){
        double t=sat((x-scrubX)/scrubW);
        seek(plot.open?plot.tickAt(t):int(game.run.size()*t));return;
    }
    if(!rig.drag)return;
    if(screen==Screen::Lab&&bench.picking&&norm2(bench.press-V{x,y})<16.)return;
    bench.picking=false;
    orbit(dx,dy);
}
void Pilot::orbit(double dx,double dy){
    if(testStand){auto& a=*testStand;a.yaw=wrap(a.yaw+dx*.008);a.pitch=clamp(a.pitch+dy*.005,-.16,1.52);return;}
    if(orbiting()){
        plot.yaw=wrap(plot.yaw+dx*.007);
        plot.pitch=clamp(plot.pitch+dy*.004,-.18,1.52);return;
    }
    if(screen==Screen::Lab){
        if(bench.sectionView&&!bench.hidden){
            bench.pan+=V{dx,dy};
            return;
        }
        bench.azimuth+=dx*.007;bench.elevation=clamp(bench.elevation+dy*.004,-.08,1.565);
        return;
    }
    if(screen==Screen::Studio||screen==Screen::Home){
        rig.manual=true;
        rig.azimuth+=dx*.007;
        if(rig.showcase==1||rig.showcase==2){
            rig.azimuth=clamp(rig.azimuth,-1.37,1.37);
            rig.elevation=clamp(rig.elevation+dy*.004,-.82,.94);
        }else{
            if(rig.showcase==3)rig.azimuth=clamp(rig.azimuth,.17,pi-.17);
            if(rig.showcase==4)rig.azimuth=clamp(rig.azimuth,-.55,2.);
            if(rig.showcase==5||rig.showcase==6)rig.azimuth=clamp(rig.azimuth,-1.7,1.7);
            rig.elevation=clamp(rig.elevation+dy*.004,-.055,1.42);
        }
        return;
    }
    if(screen==Screen::Comparison){
        rig.orbit+=dx*.008;rig.incline=clamp(rig.incline+dy*.004,-.18,.74);
    }else if(screen==Screen::Inspect||config.view==3){
        rig.orbit+=dx*.007;rig.incline=clamp(rig.incline+dy*.004,-.15,1.52);
    }else{
        rig.headingOffset=clamp(rig.headingOffset+dx*.006,-pi,pi);
        rig.pitchOffset=clamp(rig.pitchOffset+dy*.004,-1.,1.);
    }
}
void Pilot::scroll(double delta){
    if(navigator.planning)return;
    if(quitPrompt)return;
    if(workshop.open){if(delta)tap(delta>0.?Key::Up:Key::Down);return;}
    if(bindings.open){if(delta&&!bindings.waiting)tap(delta>0.?Key::Up:Key::Down);return;}
    if(picker.active()||screen==Screen::Coach||tracksMenu()){if(delta)tap(delta>0.?Key::FrameNext:Key::FrameBack);return;}
    if(screen==Screen::Photo){photo.scroll(delta);return;}
    if(screen==Screen::Tour){if(delta)tap(delta>0.?Key::Left:Key::Right);return;}
    if(screen==Screen::Discover){if(delta)tap(delta>0.?Key::Up:Key::Down);return;}
    if(rollingRoad){rollingRoad->zoom=clamp(rollingRoad->zoom*std::exp(-delta*.05),.55,1.35);return;}
    if(testStand){if(delta)tap(delta>0.?Key::Right:Key::Left);return;}
    if(screen==Screen::Repeat){tap(delta>0.?Key::Up:Key::Down);return;}
    if(orbiting()){
        double closest=plot.wheelSelected()?(paired()?.234:.30):.47;
        plot.distance=clamp(plot.distance*std::exp(-delta*.05),closest,2.4);return;
    }
    if(screen==Screen::Lab){
        if(bench.help||((bench.map.active||bench.ruler.active()||bench.footwell>=0)&&!bench.hidden))return;
        if(bench.sectionView&&!bench.hidden)scaleSection(delta);
        else bench.zoom=clamp(bench.zoom*std::exp(-delta*.043),.19,2.1);
        return;
    }
    if(screen==Screen::Studio||screen==Screen::Home){
        rig.magnification=clamp(rig.magnification*std::exp(-delta*.045),screen==Screen::Studio?.38:.84,1.47);
        rig.manual=true;return;
    }
    if(screen==Screen::Highlights){if(delta)tap(delta>0.?Key::Up:Key::Down);return;}
    if(screen==Screen::Log){cursor=clamp(cursor+(delta>0?-1:1),0,rowCount()-1);return;}
    if(screen==Screen::Library){if(shelf.replace<0&&!shelf.busy())cursor=clamp(cursor+(delta>0?-1:1),0,rowCount()-1);return;}
    if(screen==Screen::Stations){
        if(building()){editor.change(delta>0?-1:1);return;}
        chooseStation(cursor+(delta>0?-1:1));return;
    }
    if(screen==Screen::Inspect||screen==Screen::Comparison)rig.inspectZoom=clamp(rig.inspectZoom*std::exp(-delta*.05),.27,2.1);
    else if(screen==Screen::Drive||screen==Screen::Replay)rig.zoom=clamp(rig.zoom*std::exp(-delta*.045),.6,2.55);
}
void Pilot::release(){
    photo.drag=photo.strip=photo.slide=false;
    if(screen==Screen::Lab&&bench.picking&&rig.drag&&!calculation)pickPanel(pointerX,pointerY);
    bench.picking=false;rig.drag=scrub=false;
}
void Pilot::focus(bool b){
    active=b;
    if(!b){
        picker.pending=false;
        if(rollingRoad)rollingRoad->pause(*this);
        if(screen==Screen::Coach)lesson.playing=false;
        bindings.held.fill(Key::None);bindings.waiting=false;
        if(quitPrompt){quitPrompt=false;hits.clear();lastMenu=-1;}
        listen.reset();
        feel.clear();acoustics.clear();
        carActions=false;resumeProgress=0.;
        held.fill(false);device={};raw={};rig.reset();release();
        if(screen==Screen::Drive)enter(Screen::Pause);
        if(screen==Screen::Replay)game.playing=false;
        if(screen==Screen::Lab)game.lab->playing=false;
    }
}
Driver Pilot::read(double age){
    bool gas=pressed(Key::Up)||pressed(Key::W),brake=pressed(Key::Down)||pressed(Key::S)||pressed(Key::Space);
    int turn=int(pressed(Key::A)||pressed(Key::Left))-int(pressed(Key::D)||pressed(Key::Right));
    Driver u=device;
    if(axes.readAt>0.&&gamepad&&!wheel&&config.steamAxes!=2&&screen==Screen::Drive){
        if(auto sample=axes.at(age)){
            auto& report=sample->axes;
            if(config.steamAxes==1){
                u.steer=report.stick;u.power=report.gas;u.brake=report.brake;
            }else{
                using touch::triton::recordedAxis;
                auto latest=axes.at(0.);
                if(latest){
                    u.steer=recordedAxis(sample->centered,latest->centered,u.steer);
                    u.power=recordedAxis(report.gas,latest->axes.gas,u.power);
                    u.brake=recordedAxis(report.brake,latest->axes.brake,u.brake);
                }else{
                    u.steer=sample->centered;u.power=report.gas;u.brake=report.brake;
                }
            }
        }else{
            // A newly connected pad may only cover the end of this
            // frame. Don't apply its first command to earlier ticks.
            u.steer=u.power=u.brake=0.;
        }
    }
    if(gas||brake||turn||pressed(Key::Park)){
        usingPad=u.analog&&((!turn&&abs(u.steer)>.1)||u.power>.05||u.brake>.05||u.park>.05);
        if(turn){u.steer=turn;u.keysSteer=true;}
        if(gas)u.power=1;
        if(brake)u.brake=1;
        if(pressed(Key::Park))u.park=1;
    }else if(u.analog&&(u.power>.05||abs(u.steer)>.1||u.brake>.05||u.park>.05))usingPad=true;
    if(game.mode==Mode::Compare)u.power=0;
    return u;
}
void Pilot::step(Driver in){
    previous=sample(game.shown());
    if(!awaitingStart())observe(game.shown().state,game.shown().frame());
    if(screen==Screen::Replay){
        game.replayTick();
        if(paired())experiment.sync(game.playHead);
    }else{
        if((game.timing.staged||game.practiceStart()||game.chasing())&&releasePedals){
            if(in.power<=.04&&in.brake<=.04&&in.park<=.1)releasePedals=false;
            in.power=in.brake=in.park=0;
        }
        auto before=game.car.state.tick;
        game.tick(in);
        if(screen==Screen::Drive&&game.car.state.tick==before+1){
            album.book.step(game);
            if(school.racing())school.observe(*this);
        }
    }
    if(!awaitingStart())observe(game.shown().state,game.shown().frame());
    if(monitor)monitor->sample(game.car,config.tactile);
    if(screen==Screen::Drive&&game.progress.result.ended){
        if(game.mode==Mode::Compare)compareMask|=1<<game.comparison;
        enter(Screen::Result);
    }
    ticks++;lastSteps++;
}
audio::Mix Pilot::audioSignal(){
    if(!active||config.mute||!config.volume){acoustics.clear();return {};}
    double gain=config.volume/100.;
    if(benchRunning())return acoustics.take(rollingRoad->preview->car,false,gain);
    if(soundPage()&&listen)return listen->take(gain);
    if(screen==Screen::Coach&&lesson.source&&lesson.playing&&!lesson.seeking()&&lesson.display<lesson.source->size())
        return acoustics.take(lesson.example->shown(),lesson.view==1,gain,lesson.speed());
    if(awaitingStart()||(!live()&&!playingImpact())){acoustics.clear();return {};}
    bool lab=screen==Screen::Lab&&game.lab;
    double rate=lab?game.lab->rate:screen==Screen::Replay?game.playback:1.;
    return acoustics.take(game.shown(),lab?bench.camera==4:config.view==1,gain,rate);
}
void Pilot::tick(double elapsed,bool betweenDraws){
    dt=clamp(elapsed,0.,.1);time+=dt;since+=dt;
    if(shelf.busy()&&active)updateTransfer();
    album.update(*this);
    if(screen==Screen::Tour){mountains.update(*this);return;}
    if(screen==Screen::Discover){discover.update(*this);return;}
    if(rollingRoad){
        if(elapsed>.35||!active)rollingRoad->pause(*this);
        rollingRoad->update(*this);return;
    }
    if(screen==Screen::Highlights){noticeLeft=max(0.,noticeLeft-dt);return;}
    if(screen==Screen::Coach){lesson.update(*this);return;}
    if(picker.active()){picker.update(*this);return;}
    if(screen==Screen::Photo){photo.update(*this);return;}
    if(screen==Screen::Repeat)experiment.update(*this);
    if(listen&&(!soundPage()||!active||elapsed>.35||config.mute||config.volume==0||!listen->advance(dt)))
        listen.reset();
    if(feel.test>=0.){
        feel.test+=dt;
        if(feel.test>=touch::demoTime||elapsed>.35||screen!=Screen::Settings||page!=3||!active)feel.clear();
    }
    if(screen==Screen::Settings&&page==3&&active&&gamepad&&!wheel&&config.vibrate&&
       feel.test<0.&&!feel.check.open()&&elapsed<=.105){
        // The preview always uses Direct, with the player's calibration
        // applied to each axis. Leave the paused driver's filters untouched.
        auto response=game.response;
        auto input=response.shape(device,1,Controls::Raw,0.);
        feel.trial.update(input.brake,input.power,time,input.steer,cursor==touch::Tires);
    }
    else feel.trial.clear();
    if(screen==Screen::Studio){
        bool doors=rig.showcase==8&&!rig.collapsed;
        bool spread=rig.showcase==7&&!rig.collapsed;
        bool lid=doors||rig.showcase==5||rig.showcase==6;
        rig.doors=sat(rig.doors+dt*(doors?.91:-1.62));
        rig.lift=sat(rig.lift+dt*(lid?.90:-1.27));
        rig.spread=sat(rig.spread+dt*(spread?.79:-1.45));
    }else rig.lift=rig.spread=rig.doors=0.;
    noticeLeft=max(0.,noticeLeft-dt);
    if(screen==Screen::Inspect){
        rig.orbit+=dt*1.35*(pressed(Key::Right)-pressed(Key::Left));
        rig.incline=clamp(rig.incline+dt*(pressed(Key::Up)-pressed(Key::Down)),-.12,1.52);
    }
    if(guide::preview(*this)&&active)guide::play(*this,dt);
    if(screen==Screen::Comparison&&active)game.study->advance(dt);
    if(screen==Screen::Lab&&active&&!bench.help){
        updateLab();
        if(playingImpact()){
            // The clip has every solved state. A 2 ms force peak, a
            // broken hinge and a rebound may all fall inside one draw.
            auto& lab=*game.lab;
            int begin=lab.index;
            observe(lab.view.state,lab.view.frame());
            lab.advance(dt);
            for(int j=begin+1;j<=lab.index;j++)observe(lab.clip.frames[j],lab.clip.frame(j));
        }else{feel.pickup.clear();acoustics.clear();}
    }
    if(calibrating){
        axisLo=min(axisLo,device.steer);axisHi=max(axisHi,device.steer);
        gasPeak=max(gasPeak,device.power);brakePeak=max(brakePeak,device.brake);
    }
    lastSteps=0;workMS=0;maxStepMS=0;
    if(!live()||!active)return;
    // A sleep, window move or debugger break is a pause. Never vary the solver step.
    if(elapsed>.5){if(screen==Screen::Drive)enter(Screen::Pause);else game.playing=false;return;}
    if(screen==Screen::Drive&&!awaitingStart())driveTime+=dt;
    auto begin=steady_clock::now();
    accumulator+=max(0.,elapsed)*(screen==Screen::Replay?game.playback:1.);
    raw=read();
    if(screen==Screen::Drive){
        // A 60 Hz frame normally spans four Puck reports and eight or
        // nine simulation ticks. Resolve each tick at its own deadline.
        // Keep any commands still waiting after a long collision frame.
        double due=accumulator-spec::tick*commands.size();
        while(due+1.e-10>=spec::tick){
            due-=spec::tick;
            commands.push_back(axes.readAt>0.?read(due):raw);
        }
    }
    // On a late draw, one fixed 12.5 ms allowance could leave a whole
    // refresh worth of work queued, frame after frame. Budget up to
    // three refreshes based on time owed. Reserve room for the slowest
    // step in a batch, instruments and encoding the next Metal frame.
    constexpr double frame=1./60.;
    double slots=clamp(ceil((accumulator-2*spec::tick)/frame),1.,3.);
    double budgetMS=betweenDraws?DriveClock::allowanceMS(accumulator):1000.*frame*slots-6.25;
    while(accumulator+1.e-10>=spec::tick&&live()&&lastSteps<120){
        auto start=steady_clock::now();
        accumulator-=spec::tick;
        if(!commands.empty()){raw=commands.front();commands.pop_front();}
        step(raw);
        maxStepMS=max(maxStepMS,ms(start));
        // During a severe collision retain the remaining ticks as debt
        // while allowing drawing and controls to run between batches.
        if(ms(begin)>=budgetMS)break;
    }
    workMS=ms(begin);
}

namespace {
void obstruction(Camera& c,const Car& car,V center){
    const auto& road=car.spec.road;
    if(!onSite(road))return;
    c.position.z=max(c.position.z,car.state.soil.height(road,c.position)+.26);
    // Raise the boom over low barriers, shorten it in front of tall obstacles.
    V ray=c.position-center;
    double limit=1;
    for(const auto& o:terrainFor(road).objects){
        if(!o.deployed(road.track))continue;
        if(abs(center.x-o.center.x)>o.half.x+norm(ray)+4||abs(center.y-o.center.y)>o.half.y+norm(ray)+4)continue;
        auto r=o.rotation();
        V a=r.inv(center-o.center),b=r.inv(ray);
        double near=0,far=1;
        for(int j=0;j<3;j++){
            double h=o.half[j]+.13;
            if(abs(b[j])<1e-8){if(abs(a[j])>h){far=-1;break;}continue;}
            double u=(-h-a[j])/b[j],v=(h-a[j])/b[j];
            near=max(near,min(u,v));far=min(far,max(u,v));
        }
        if(near>=far||near<=0)continue;
        double up=o.center.z+o.half.z-center.z+.32;
        if(up<1.6&&near>.11){c.position.z=max(c.position.z,center.z+up/near);ray=c.position-center;}
        else if(near*norm(ray)>2.35)limit=min(limit,near);
        else if(up>0&&near>.1){c.position.z=max(c.position.z,center.z+up/near);ray=c.position-center;}
    }
    if(arch::near(road,center,norm(ray)+.3)){
        // The level pad does not represent the overhead deck. Sweep a
        // narrow lens clearance along the boom, including in free orbit.
        double distance=norm(ray);
        if(distance>.3)for(double s=.2;s<distance*limit+.16;s+=.16){
            arch::SurfacePoint q;
            if(arch::query(center+ray*(min(distance,s)/distance),.17,q)){
                limit=min(limit,max(.165,(s-.21)/distance));
                break;
            }
        }
    }
    const auto& bank=car.state.bridges;
    if(bank.near(road,center,norm(ray)+.3)){
        double distance=norm(ray);
        if(distance>.3)for(double s=.2;s<distance*limit+.15;s+=.12){
            tilt::Contact face;
            if(bank.query(center+ray*(min(distance,s)/distance),.17,face)){
                limit=min(limit,max(.10,(s-.22)/distance));
                break;
            }
        }
    }
    c.position=center+ray*limit;
}
// A world-vertical chase boom passes through the track at 90 degrees.
// Carry the local frame around the loop. Offset the boom by the actual
// change in surface height over its chord, even with rear view held.
void followRibbon(Camera& camera,V center,Pose pose,const arch::SurfacePoint& point,
                  double turn,double elevation,double scale,bool orbit,bool rear){
    V up=point.up;
    V front=unit(reject(pose.r.a,up),point.tangent());
    V side=cross(up,front);
    V dir=rear?-front:front*cos(turn)+side*sin(turn);
    double tilt=rear?.235:elevation;
    double span=orbit?7.95*scale:7.04*scale;
    V boom=dir*(span*cos(tilt)*(orbit?1.:-1.));
    double ds=dot(boom,point.tangent());
    V bend=arch::sample(point.s+ds).at-arch::sample(point.s).at-
           (point.tangent()+Y*arch::pitch)*ds;
    V aim=center+dir*(orbit?0.:2.4*scale)+up*(orbit?0.:.19);
    camera.position=center+boom+bend+up*(span*sin(tilt)+.07);
    camera.target=aim;camera.up=up;
    arch::SurfacePoint eye;
    if(arch::query(camera.position,.675,eye)&&eye.face&&eye.height<.675)
        camera.position+=eye.up*(.675-eye.height);
}
}
void Motion::preset(int view){
    showcase=view;manual=true;magnification=1;collapsed=false;
    constexpr double yaw[]={.767,-.035,0,1.439,.792,.51,-.246,.998,1.903};
    constexpr double pitch[]={.138,.19,.212,.136,.252,.4,.976,.425,.322};
    azimuth=yaw[view];elevation=pitch[view];
}
Camera Motion::camera(const Car& car,const PoseSample& s,Screen page,const Settings& settings,double dt,double time,double aspect,bool idle){
    auto p=s.pose;auto& state=car.state;
    auto& a=p.r.a;Camera c{};
    double speed=abs(s.velocity);
    bool inspect=page==Screen::Inspect;
    double fade=cut?1.:1-std::exp(-dt*13.);
    acceleration=mix(acceleration,cap(state.seatG-Z*gravity,33.),fade);
    if(!drag){headingOffset=relax(headingOffset,0,9.,dt);pitchOffset=relax(pitchOffset,0,9.,dt);}
    if(cut)yaw=angle(a);
    cut=false;
    V front=unit(a.flat(),heading(yaw));
    double slip=wrap(angle(state.v)-angle(front));
    double aim=angle(front)+((s.velocity>1)?clamp(slip,-.65,.65)*.32*smooth(4,17,speed):0.);
    if(norm2(a.flat())>.12)yaw+=wrap(aim-yaw)*(1-std::exp(-dt*9.5));
    V center=p*V{1.37,0,.68};
    if(page==Screen::Comparison){
        bool impact=car.frame().p.y<600;
        V focus=impact?V{2.74,.61,.397}:V{1.8,0,.32};
        double theta=orbit+(impact?1.967:2.99);
        double h=incline+(impact?.208:.727);
        double distance=(impact?2.36:9.78)*inspectZoom;
        V ray=heading(theta)*cos(h)+Z*sin(h);
        c={p*(focus+ray*distance),p*focus,Z,impact?36.:45.};
        c.view=3;c.shift=clamp(.304*1.78/aspect,.18,.41);return c;
    }
    if(idle){
        bool full=page==Screen::Studio;
        double t=azimuth+(manual?0:.095*sin(time*.108));
        double phi=elevation+(manual?0:.016*sin(.171*time));
        V ray=heading(t)*cos(phi)+Z*sin(phi);
        if(full&&(showcase==1||showcase==2)){
            V origin=showcase==1?eye:V{.864,0,1.20};
            V dir=heading(t)*cos(phi)-Z*sin(phi);
            c={p*origin,p*(origin+dir),p.r.c,clamp((showcase==1?63.:53.)*magnification,22.,83.)};
            c.near=.026;c.view=1;return c;
        }
        V focus{1.38+.295*cos(t),0,.671};
        double length=7.30;
        if(!full)length*=max(1.,1.43/aspect);
        double lens=clamp((full?25.6:31.1)*1.78/aspect,full?17.:21.,full?36.:45.);
        if(full&&showcase==3){focus={2.875,.82,.39};length=1.86;lens=34;}
        if(full&&showcase==4){focus={3.417,.63,.684};length=1.26;lens=29;}
        if(full&&showcase==5){focus={3.052,0,1.128};length=3.63;lens=33.2;}
        if(full&&showcase==6){focus={3.09,0,.68};length=2.49;lens=34.8;}
        if(full&&showcase>=7){
            focus={1.36,0,.863};
            length=showcase==7?10.82:8.38;
            lens=29.4*clamp(1.70/aspect,1.,1.49);
        }
        if(showcase==0)lens*=1.-.19*sq(cos(t));
        c={p*(focus+ray*length),p*focus,p.r.c,lens*magnification};
        if(!full)c.shift=clamp(.347*1.77/aspect,.254,.39);
        c.view=3;return c;
    }
    double dx=headingOffset-lookX*2.35,dy=pitchOffset-lookY*.42;
    if(inspect||settings.view==3){
        if(inspect)center=p*V{1.43,0,.66};
        V boom=heading(angle(front)+orbit-lookX*pi)*cos(incline)+Z*sin(incline);
        c={center+boom*(inspect?7.34*inspectZoom:7.95*zoom),center,Z,inspect?32.8:44.};
        if(inspect)c.shift=clamp(.29*1.76/aspect,.14,.40);
        c.view=3;
    }else if(settings.view==1||settings.view==2){
        bool cockpit=settings.view==1;
        V seat=eye;
        if(cockpit)seat-=cap(acceleration*.00174,.041)*(settings.movement*.01);
        V position=p*(cockpit?seat:V{2.43,.2,1.098});
        double lean=cockpit?.006*acceleration.y*(settings.movement*.01):0;
        M orientation=p.r*rz(clamp(dx+lean,-1.44,1.44))*ry((cockpit?.153:.069)+dy);
        V up=orientation.c;
        if(cockpit&&settings.stabilize)up=unit(mix(up,Z,.61*smooth(.25,.89,up.z)),up);
        c={position,position+orientation.a*8,up,cockpit?61.:54.};
        c.near=.034;c.view=settings.view;
    }else if(settings.view==4){
        V pos=p*V{1.055,1.174,.505};
        c={pos,p*V{3.69,.881,.28},p.r.c,65.};c.view=4;
    }else{
        double pitch=clamp(a.z,-.26,.26)*smooth(.12,.83,p.r.c.z);
        double theta=clamp(.235+dy,-.17,1.35);
        V dir=heading(yaw+dx);
        V boom=dir*(-cos(theta))+Z*(sin(theta)-pitch*.71);
        V base=p*V{1.38,0,.54};
        double distance=clamp(zoom*settings.distance*.01,.6,2.55);
        c.position=base+boom*(7.04*distance)+Z*.17;
        c.target=base+dir*(2.68*distance)+Z*(.275+pitch*2.65);
        c.fov=49.3+3.1*smooth(9,53,speed);
    }
    if(rear&&!inspect){
        if(settings.view==1||settings.view==2){
            c.position=p*V{-.998,0,1.04};c.target=c.position-p.r.a*7-Z*.45;c.fov=58;c.up=p.r.c;c.view=5;
        }else c={center+front*7.04+Z*1.65,center-front*1.69+Z*.19,Z,49.5};
    }
    if(!inspect&&(c.view==0||c.view==3)&&arch::near(car.spec.road,center,5.)){
        arch::SurfacePoint point;
        if(arch::query(center,4.7,point)&&point.face&&point.height>=0.&&dot(p.r.c,point.up)>.28){
            bool orbitMode=c.view==3;
            double length=orbitMode?zoom:clamp(zoom*settings.distance*.01,.6,2.55);
            double rise=orbitMode?incline:clamp(.238+dy,-.17,1.35);
            followRibbon(c,center,p,point,orbitMode?orbit-lookX*pi:dx,rise,length,orbitMode,rear);
        }else if(c.view==0&&center.z>5.){
            // After a fall, keep the ground stable and show the landing.
            c={center+V{-9.,-13.,5.},center-Z*1.1,Z,46.};
        }
    }
    if(c.view==0||c.view==3)obstruction(c,car,center);
    if(!inspect)c.fov*=settings.zoom;
    return c;
}
double Pilot::unitScale(double w,double h)const{
    double s=min(w/1330.,h/900.);
    return screen==Screen::Drive?min({s*config.video.hud*.01,w/1240.,h/795.}):s;
}
bool Pilot::parkingCamera()const{
    if(!config.mirror||(screen!=Screen::Drive&&screen!=Screen::Replay)||
       !rear::engaged(game)||paired()||tires.showing(*this))return false;
    if(config.view==1&&!diagnostics)return true;
    return !hideHUD&&!carActions&&!monitor&&!(screen==Screen::Replay&&plot.open);
}
std::optional<Rect> Pilot::parkingInset()const{
    if(!parkingCamera()||(config.view==1&&!diagnostics))return {};
    double w=min(clamp(width*.305,348.,498.),height*.405*352./216.);
    double h=w*216./352.,y=screen==Screen::Replay?110.:config.video.monitor?196.:102.;
    return Rect{width-w-42.,y,w,h};
}
Frame Pilot::frame(double aspect){
    auto scale=unitScale(aspect,1.);
    width=aspect/scale;height=1./scale;
    Frame f;f.now=time;f.paint=finishes[config.paint].paint;
    f.video=config.video;
    if(screen==Screen::Tour){mountains.frame(*this,f,aspect);return f;}
    if(screen==Screen::Discover){discover.frame(*this,f,aspect);return f;}
    if(screen==Screen::School){school.frame(*this,f,aspect);return f;}
    f.concealPlates=school.racing();
    if(screen==Screen::Highlights){album.frame(*this,f,aspect);return f;}
    if(screen==Screen::Coach){lesson.frame(*this,f,aspect);return f;}
    if(screen==Screen::Photo){photo.frame(*this,f);return f;}
    f.mountainNotes=config.mountainNotes;
    f.cabinPage=(screen==Screen::Drive||screen==Screen::Replay)&&!game.blind()?diagnostics:0;
    if(dt>.001&&dt<.5)displayPeriod=relax(displayPeriod,dt,3.8,dt);
    PoseSample shown=sample(game.shown());
    if(live()&&!paired()&&!(screen==Screen::Replay&&plot.open&&!hideHUD))shown=blend(previous,shown,sat(accumulator/spec::tick));
    f.interpolated=shown;
    if(rollingRoad){rollingRoad->frame(*this,f,aspect);return f;}
    if(testStand){standFrame(f,aspect);return f;}
    if(building()){editor.frame(*this,f,aspect);return f;}
    if(guide::preview(*this)){guide::setCamera(f,*this,aspect);return f;}
    if(screen==Screen::Lab){bench.setFrame(f,*game.lab,aspect);return f;}
    f.camera=rig.camera(game.shown(),shown,screen,config,dt,time,aspect,atHome());
    if(screen==Screen::Result&&game.mode==Mode::Trials&&game.attempt.struck&&
       game.attempt.goal().rule==series::Rule::Impact){
        // Keep the crushed face visible to the right of the result menu.
        auto body=shown.pose;
        bool pole=game.attempt.goal().fixture==2;
        V focus=body*V{1.36,0.,.61};
        V eye=body*V{pole?5.15:2.55,-4.77,2.52};
        f.camera={eye,focus-Y*.23,Z,37.};
        obstruction(f.camera,game.car,focus);
    }
    if(game.studying()&&game.study->stage!=Comparison::Impact&&game.study->ghost){
        V d=game.study->reference().pose.p-shown.pose.p;
        f.camera.position+=d*.457;f.camera.target+=d*.457;
    }
    f.garage=atHome()&&!picture();f.lamps=!f.garage||rig.lights;
    if(picture()){
        // Place the parked car in open daylight, with the settings on
        // the left. From the pause menu retain the actual driving view
        // for full-screen comparisons at the same instant.
        if(atHome()||!fullPreview){
            const auto body=shown.pose;
            V focus=body*V{1.36,0.,.61};
            // Fit the field of view to the available right-hand panel.
            const double left=(105.+min(width*.53,817.))/width;
            const double fov=2.*std::atan(.438/max(.3,aspect*(1.-left)))/deg;
            f.camera={body*V{6.5,4.87,1.96},focus+Z*.15,Z,fullPreview?33.:max(43.,fov)};
            f.camera.shift=fullPreview?0.:left+.026;
            obstruction(f.camera,game.car,focus);
        }
    }
    if(screen==Screen::Studio){
        f.bonnet=bay::openAngle*smooth(0.,1.,rig.lift);
        f.service=rig.showcase==6&&rig.lift>.58;
        if(rig.spread>0||rig.doors>0){
            f.exploded=true;
            f.offsets=openClosures(smooth(0.,1.,rig.doors));
            auto parts=spreadParts(smooth(0.,1.,rig.spread));
            for(int j=1;j<panelCount;j++)f.offsets[j].p+=parts[j].p;
        }
    }
    f.inspection=screen==Screen::Inspect;f.xray=f.inspection&&xray;
    if(orbiting()){
        const bool pair=paired();
        const bool graph=plot.open&&!hideHUD;
        const double raise=graph?clamp(345./max(900.,1330./aspect),.12,.39):hideHUD?0.:.072;
        // Match the angle and scale relative to each car, even when braking
        // or a suspension impact has put the cars in quite different places.
        // With the graphs closed, a lane shot is often many metres in
        // front of both cars. Keep the same line of sight on the side
        // with no ball, so the standing pins are easy to compare.
        std::optional<playground::Shot> left,right;
        if(pair&&!plot.open&&experiment.objects()){
            left=playground::flight(experiment.job->original->shown());
            right=playground::flight(game.shown());
        }
        int post=-1;
        if(pair&&experiment.request.factor==variation::TireStacks&&!plot.wheelSelected()){
            post=stackView::target(experiment.job->original->shown());
            if(post<0)post=stackView::target(game.shown());
        }
        // Keep the pit stationary between the two cameras, including a
        // comparison which has replaced all the free belts with asphalt.
        int rigAddress=-1;
        V rigFocus{};
        if(graph&&(plot.group==telemetry::BeltSpeed||plot.group==telemetry::BeltEnergy)){
            auto& vehicle=game.shown();
            auto& baseline=pair?experiment.job->original->shown():vehicle;
            double near=vehicle.frame().p.x+spec::base*.5;
            double original=baseline.frame().p.x+spec::base*.5;
            double peak=-1.;
            for(int i=0;i<rollers::positions;i++){
                if(plot.solo>=0&&plot.solo!=i%4)continue;
                const auto& a=vehicle.state.drums.rotors[i];
                const auto& b=baseline.state.drums.rotors[i];
                bool energy=plot.group==telemetry::BeltEnergy;
                double change=energy?a.contact-b.contact:a.speed-b.speed;
                double value=pair?abs(change):energy?a.contact:abs(a.speed);
                if(value>peak&&value>.0001){rigAddress=i;peak=value;}
            }
            if(rigAddress>=0){
                double x=builder::begin+(rigAddress/4+.5)*builder::length+(rigAddress&2?-3.14:3.14);
                double axle=.5*(near+original);
                // At close zoom a belt fills the frame. Pull out to put
                // the car and the pit in context during the initial run.
                rigFocus={x+clamp(axle-x,-4.,4.)*.88*smooth(.28,.92,plot.distance),
                          builder::center+side(rigAddress%4)*.79*smooth(.86,.30,plot.distance),.24};
            }
        }
        auto view=[&](const Car& c){
            const auto body=c.frame();
            if(post>=0){
                auto cam=stackView::compare(post,aspect,raise,plot);
                obstruction(cam,c,cam.target);
                return cam;
            }
            if(left||right){
                const auto& shot=left&&right?(&c==&game.shown()?*right:*left):(left?*left:*right);
                if(experiment.job->changeShot()){
                    // Compare the line across the lane, not just ball speed.
                    // Share a camera aimed down the middle while both balls
                    // are in range. Widen smoothly as they roll apart.
                    V a=left?left->centre:shot.centre,b=right?right->centre:shot.centre;
                    V aim=.5*(a+b);
                    aim.y=builder::center+.83*copysign(max(0.,abs(aim.y-builder::center)-1.2),aim.y-builder::center);
                    double height=max(0.,max(a.z,b.z)-1.);
                    aim.z=mix(aim.z,1.+.44*height,smooth(.15,2.,height));
                    double pitch=clamp(plot.pitch+.72,.035,1.49);
                    V dir=heading(plot.yaw+pi-1.04)*cos(pitch)+Z*sin(pitch);
                    double span=max(gap(a,aim),gap(b,aim));
                    double field=max(9.3+1.6*height,(15.8+5.25*max(0.,span-1.06))/aspect);
                    Camera cam{aim+dir*max(2.36,field*plot.distance),aim,Z,40.5};
                    cam.view=3;cam.raise=raise;
                    obstruction(cam,c,aim);
                    return cam;
                }
                if(experiment.request.factor==variation::TargetMass){
                    // Two telephoto views lose the difference in range.
                    // Give both halves a common focus after the launch.
                    auto a=left?left->centre:shot.centre,b=right?right->centre:shot.centre;
                    double height=max(0.,max(a.z,b.z)-1.2);
                    V focus=.5*(a+b);
                    focus.z=mix(focus.z,.5*(max(a.z,b.z)+.68),smooth(0.,2.,height));
                    V dir=heading(plot.yaw+.266)*cos(clamp(plot.pitch+.17,.01,1.48))+
                          Z*sin(clamp(plot.pitch+.17,.01,1.48));
                    double field=max(8.7+1.94*height,(15.8+3.1*gap(a,b))/aspect);
                    Camera cam{focus+dir*max(2.36,field*plot.distance),focus,Z,40.5};
                    cam.view=3;cam.raise=raise;
                    obstruction(cam,c,focus);
                    return cam;
                }
                double pitch=clamp(plot.pitch+.31,-.1,1.42);
                V dir=heading(plot.yaw)*cos(pitch)+Z*sin(pitch);
                Camera cam{shot.centre+dir*max(2.36,max(6.6,12.7/aspect)*plot.distance),shot.centre,Z,40.5};
                cam.view=3;cam.raise=raise;
                obstruction(cam,c,shot.centre);
                return cam;
            }
            V focus=body*V{1.37,0.,.67};
            double d=plot.distance;
            if(rigAddress>=0){
                double elevation=clamp(plot.pitch+.61,.07,1.52);
                V dir=heading(plot.yaw+1.69)*cos(elevation)+Z*sin(elevation);
                Camera cam{rigFocus+dir*max(2.42,max(13.45,(pair?23.5:15.)/aspect)*d),rigFocus,Z,40.5};
                cam.view=3;cam.raise=raise;
                obstruction(cam,c,rigFocus);
                return cam;
            }
            if(plot.group==telemetry::Squeeze&&graph){
                // Keep both lenses on the same part of the nose when a
                // lighter object leaves the car sooner in one replay.
                V p=pair&&experiment.request.factor==variation::TargetMass?
                    experiment.job->result.a.targetAt:game.car.state.shell.impactFrame.episodeAt;
                p.z=.78;
                focus=body*p;
                V dir=heading(angle(body.r.a)+plot.yaw+.42)*cos(plot.pitch)+Z*sin(plot.pitch);
                Camera cam{focus+dir*max(2.16,max(5.16,(pair?9.8:5.85)/aspect)*d),focus,Z,40.5};
                cam.view=3;cam.raise=raise;
                obstruction(cam,c,focus);
                return cam;
            }
            if(plot.wheelSelected()){
                // A close orbit follows the hub. This also follows a wheel
                // that has torn away. Zoom out to frame the whole car again.
                int i=plot.solo;
                auto& w=c.state.wheels[i];
                V hub=w.detached?w.freePos:body*geometry(w,i,c.state.rack.travel).point;
                focus=mix(focus,hub,smooth(.97,.48,d));
            }else if(plot.group==telemetry::Strike&&plot.solo==0){
                auto& hit=game.car.state.shell.impactFrame;
                if(hit.hit()){
                    V contact={clamp(hit.first.x,-.76,3.54),clamp(hit.first.y,-.89,.89),clamp(hit.first.z,.36,1.24)};
                    focus=mix(focus,body*contact,smooth(1.,.51,d));
                }
            }
            V dir=heading(angle(body.r.a)+plot.yaw)*cos(plot.pitch)+Z*sin(plot.pitch);
            double distance=pair?max(7.14,14.6/aspect):6.37;
            // Leave room under the contact point for the three band readings.
            double inset=graph&&plot.showBands()?smooth(.72,.41,d):0.;
            Camera cam{focus+dir*max(2.07+.42*inset,distance*d),focus,Z,40.5};
            cam.view=3;cam.raise=raise+.043*inset;
            obstruction(cam,c,focus);
            return cam;
        };
        f.camera=view(game.shown());
        f.flatView=graph&&plot.group==telemetry::FlatSpots;
        f.thermogram=graph&&plot.group==telemetry::Skin;
        if(!hideHUD)f.inspectionLight=smooth(1.09,.4,plot.distance);
        if(pair){
            f.original=experiment.job->original;
            f.originalCamera=view(f.original->shown());
        }
    }else if(screen==Screen::Replay&&!hideHUD&&plot.open){
        f.camera.fov=min(f.camera.fov*1.12,97.);
        f.camera.raise=clamp(345./max(900.,1330./aspect),.12,.39);
    }
    if(tires.showing(*this)){
        tires.setup(*this,f,aspect);
        obstruction(f.camera,game.shown(),f.camera.target);
        tires.camera=f.camera;
    }else if(!navigator.active()||screen!=Screen::Drive)f.spot=spotView();
    if(navigator.active())navigator.update(*this,f.camera);
    if(screen==Screen::Drive&&navigator.active()&&f.cabinPage==0&&navigator.current.valid()){
        auto& trip=f.directions.emplace();
        trip.goal=navigator.current.field->place;
        trip.arrived=navigator.arrival>=0.;
        auto& alerts=navigator.alerts;
        if(!trip.arrived)
            trip.hint=alerts[alerts[1].label&&(!alerts[0].label||alerts[1].distance<=alerts[0].distance)].text(true);
        trip.distance=navigator.fix.metres+navigator.fix.gap;
        auto& line=navigator.current.route;
        trip.points.reserve(line.line.size()+1);
        trip.points.push_back(navigator.fix.point);
        for(size_t i=1;i<line.line.size();++i)
            if(line.remaining[i]<navigator.fix.metres)trip.points.push_back(line.line[i]);
    }
    if(showsLine()){
        const auto marks=racingLine.visible(racingLine.sample(game));
        f.arrows.assign(marks.begin(),marks.end());
    }
    f.reverseView=parkingCamera()&&!f.original;
    f.mirror=!f.garage&&config.mirror&&(f.camera.view==1||f.camera.view==2);
    f.hud=!(screen==Screen::Studio&&rig.clean)&&
          (!hideHUD||carActions||resumeProgress>0.||(screen!=Screen::Drive&&screen!=Screen::Replay));
    return f;
}
void Pilot::present(Renderer& r,int w,int h){
    if(!overlay.ready)overlay.upload(r,overlay.rasterize(mapSheet));
    if(!canvas||int(canvas->width)!=w||int(canvas->height)!=h){
        canvas=std::make_unique<Bitmap>(w,h);lastMenu=-1;
        drawnScreen=screen;
    }
    double scale=unitScale(w,h);
    width=w/scale;height=h/scale;
    stats=r.stats();
    int cache=-1;
    if((screen==Screen::Home||screen==Screen::Studio)&&noticeLeft<=0&&!shelf.busy()){
        cache=config.paint+cursor*10+int(quitPrompt)*400000+int(padHints())*100+int(hasDrive)*200+int(rig.lights)*400+
              1000*int(screen)+2000*rig.showcase+20000*int(rig.clean)+40000*int(rig.collapsed);
    }
    if(screen==Screen::Log&&noticeLeft<=0&&!shelf.busy())cache=1000000+logPage*100+cursor*2+int(padHints());
    bool liveGuide=guide::preview(*this)||building()||screen==Screen::Photo||screen==Screen::Coach||
                   screen==Screen::Highlights||screen==Screen::School||screen==Screen::Tour||screen==Screen::Discover;
    bool still=!shelf.busy()&&!liveGuide&&!testStand&&!rollingRoad&&
        ((screen==Screen::Pause&&!tracksMenu())||screen==Screen::Events||
         (screen==Screen::Stations&&!navigator.planning));
    if(still){
        // A paused car, its records and the course are constant during
        // this visit. Keep the text and the clickable areas together.
        MenuFrame next{screen,origin,cursor,station,book,event,dayRow,entrySpeed(),insertMM,shotAngle(),selectedCM(),
                       loopChoice,game.flags,stationChanges,stationWeather,padHints(),showDays,flying,passBook,
                       oneDrive(),changed,noticeLeft>.001?game.notice:std::string{}};
        if(next!=menuFrame){menuFrame=std::move(next);lastMenu=-1;}
        cache=2000000+int(screen);
    }
    if(hudRevision!=r.hudRevision())lastMenu=-1;
    if(liveGuide||testStand||rollingRoad||screen==Screen::Drive||screen==Screen::Replay||screen==Screen::Comparison||screen==Screen::Lab){
        hits.clear();
        if(liveGuide||testStand||rollingRoad||(screen==Screen::Lab&&!bench.hidden)||(screen!=Screen::Lab&&
           (!hideHUD||carActions||resumeProgress>0.||screen==Screen::Comparison))){
            overlay.begin(width,height);
            draw();
            overlay.submit(r);
        }
    }else{
        if(cache<0||cache!=lastMenu||hits.empty()){
            ui::MenuLayer layers(overlay,width,height);
            savePin=still;mapPin.reset();
            canvas->draw([&]{
                ui::Scope scale(0,0,canvas->width/width);hits.clear();draw();
            });
            savePin=false;
            r.hud(*canvas,overlay.triangles);paintedMenus++;
        }
        if(still&&mapPin){
            overlay.begin(width,height);
            drawPin(*mapPin);
            overlay.submit(r,true);
        }
    }
    hudRevision=r.hudRevision();
    lastMenu=cache;drawnScreen=screen;draws++;
}
}

