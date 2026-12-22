#include "variation.hpp"
#include "slide.hpp"
#include "recipes.hpp"
#include "marker_rigid.hpp"
#include "apron.hpp"
#include "series.hpp"
#include <cmath>

namespace pg::variation {
namespace {
constexpr Dial controls[]={
    {"ABS","","Compare lock-up and stopping distance. Try a full brake on Split grip.",0,1,1,0,1,Controls::NoABS,telemetry::Spin},
    {"Traction control","","Try a standing launch on ice. Follow wheelspin and torque reduction.",0,1,1,0,1,Controls::NoTC,telemetry::Spin},
    {"Stability control","","Replay a slide. Watch the brake intervention and sideways speed.",0,1,1,0,1,Controls::NoESC,telemetry::Scrub},
    {"Regeneration","","Compare lift-off with free coasting. Charge and grip still limit recovery.",0,1,1,0,1,Controls::Coast,telemetry::Power},
    {"Chill mode","","Limit drive torque without changing the accelerator trace.",0,1,1,1,0,Controls::Chill,telemetry::RearMotor},
    {"Entry speed","km/h","Change the initial road speed. The car starts with matching wheel and motor speeds.",0,200,5,50,80,0,telemetry::Load},
    {"Tire pressure","kPa","Set all four cold pressures. Compare grip, impacts and the speed of a hard stop.",180,350,10,220,310,0,telemetry::Grip},
    {"Cargo","kg","Place a load in the trunk. Static ride height and inertia are recalculated.",0,180,10,150,0,0,telemetry::Load},
    {"Outside air","°C","Start with the tires and road at the same new temperature. Keep the surface type.",-20,45,5,-10,35,0,telemetry::Grip},
    {"Wind across site","m/s","Set the northward wind. A negative value blows south, regardless of heading.",-20,20,2,16,-16,0,telemetry::Scrub},
    {"Battery charge","%","Try a full pack on a downhill run. Compare motor power during lift-off.",0,100,5,100,10,0,telemetry::Power},
    {"Pack temperature","°C","Change only the initial battery temperature. Watch the power limits.",-20,55,5,-15,35,0,telemetry::Power},
    {"Stiffness","%","Change suspension and tire stiffness together. The original car is 100%.",75,135,5,80,125,0,telemetry::Travel},
    {"Damping","%","Change suspension damping. Look at oscillations after a landing.",60,150,5,65,135,0,telemetry::Travel},
    {"Tire grip","%","Scale tire grip on every surface. The original tire model is 100%.",55,125,5,75,115,0,telemetry::Grip},
    {"Body yield","%","Scale simulated yield limits. Compare permanent set and contact force on a pole strike.",75,125,5,80,120,0,telemetry::Strike},
    {"Suspension","","Swap springs, dampers, stops and linkage as a set. Keep the same height trim.",0.,2.,1.,2.,0.,0,telemetry::Heading},
    {"Height trim","mm","Raise or lower the body on the same links. Compare clearance over a crest.",-20.,20.,5.,20.,-20.,0,telemetry::Travel},
    {"Drive motors","","Turn off one inverter. The inactive motor still turns. Friction brakes replace lost regeneration on lift-off.",0.,2.,1.,1.,0.,0,telemetry::WheelDrive},
    {"Limited slip","","Fit a clutch between the wheels on one or both axles. Watch how the torque moves when one tire starts to spin.",0.,3.,1.,1.,0.,0,telemetry::WheelDrive},
    {"Weather","","Drive through rain, deep puddles, snow or ice with the same inputs and temperatures.",0.,4.,1.,2.,0.,0,telemetry::Hydro},
    {"Tread depth","mm","Fit equally worn tires on all four corners. Compare grip in standing water and during hard braking.",.6,7.1,.5,1.6,7.1,0,telemetry::Hydro},
    {"Tire set","","Fit four tires or mix front / rear. Keep the existing pressure, temperature and tread depth.",0.,double(TireSet::count*TireSet::count-1),1.,2.,0.,0,telemetry::Grip},
    {"Puncture","","Open a leak at the replay cursor. Choose a wheel and rate. Pressure falls as air escapes.",1.,8.,1.,2.,1.,0,telemetry::Inflation},
    {"Starting line","cm","Move the whole car sideways on the approach. Steering, speed and the position of the obstacle stay the same.",-100.,100.,5.,80.,0.,0,telemetry::Load},
    {"Lane","","Change a surface, clear the objects or flatten a section. The driver repeats the same inputs.",0.,double(laneChoices.size()-1),1.,1.,2.,0,telemetry::Load},
    {"Deck damping","%","Change the resistance at all twenty pivots. Car settings and steering, brake and power inputs stay the same.",25.,225.,5.,50.,175.,0,telemetry::FloorSpeed},
    {"Left curb","mm","Set the height of the 97 mm insert. Zero makes the left curb flush with the road.",0.,180.,5.,0.,97.,0,telemetry::Toe},
    {"Tire stacks","","Let the five tires slide against the straps or lock the whole stack to its post. The steel backing stays in place.",0.,1.,1.,0.,1.,0,telemetry::Strike},
    {"Target mass","%","Change the mass of all balls, drums and pins. Their size and surface stay the same. Compare the first object hit hard.",50.,200.,5.,200.,50.,0,telemetry::Squeeze},
    {"Steering time","ms","Shift steering alone. Pedals, gears, assists and all button presses keep their original timing.",-500,500,10,-100,100,0,telemetry::Input},
    {"Pedal time","ms","Move accelerator and brake together. Keep steering, parking brake, gear changes and assists on time.",-500,500,10,-100,100,0,telemetry::Input}
};
static_assert(std::size(controls)==Count);

bool enabled(Factor f,uint32_t flags){
    return bool(flags&controls[f].bit)==(f==Chill);
}
void configure(Car& car,const Source& s,Request p){
    auto& a=car.spec;
    double v=s.start.flying;
    auto launch=s.start;
    switch(p.factor){
    case LaneShape:
        if(p.value==freshGround)car.state.soil={};
        else a.road.track=altered(a.road.track,int(p.value));
        return;
    case LineOffset:
        launch=approachLine::approach(s.lane,int(p.value));
        if(s.lane==Location::Custom)launch.p.x=s.start.p.x;
        break;
    case TireStacks:
        if(p.value>0.)a.road.layout=sameSurvey(a.road.layout,adjustable(a.road)?Fixture::AdjustableCurb:curbFree(a.road)?Fixture::KerbFree:Fixture::Site);
        else a.road.layout=sameSurvey(a.road.layout,adjustable(a.road)?Fixture::FixedCurb:curbFree(a.road)?Fixture::FixedFree:Fixture::FixedSite);
        return;
    case TargetMass:a.road.contactLaw=p.value==100.?1:uint8_t(p.value);return;
    case Metering:a.road.metering=p.value==100.?0:uint8_t(p.value);return;
    case DriveUnits:a.load.drive.set(Motors(int(p.value)));return;
    case LimitedSlip:a.load.drive.set(Clutches(int(p.value)));return;
    case Conditions:a.road.weather=Weather(int(p.value));return;
    case Fitment:a.load.tires=TireSet::at(int(p.value));break;
    case TreadDepth:a.load.worn=uint8_t(71-std::lround(10.*p.value));break;
    case Hardware:a.load.kit.type=Package(int(p.value));break;
    case Height:a.load.kit.trim=int8_t(p.value);break;
    case Curb:
        a.road.curbHeight=p.value*.001;
        a.road.layout=sameSurvey(a.road.layout,trackside(a.road)?(p.value==97.?Fixture::Trackside:Fixture::TracksideCurb):
            apronOnly(a.road)?(p.value==97.?Fixture::Apron:Fixture::ApronCurb):
            fixedStacks(a.road)?(p.value==97.?Fixture::FixedSite:Fixture::FixedCurb):
            (p.value==97.?Fixture::Site:Fixture::AdjustableCurb));
        return;
    case EntrySpeed:v=p.value/3.6;break;
    case Pressure:a.coldKPa=p.value;break;
    case Ballast:a.load.ballast=p.value;break;
    case Air:a.road.pavement=a.road.air=p.value;break;
    case Wind:a.road.wind.y=p.value;return;
    case Charge:a.initialSOC=p.value*.01;break;
    case Pack:a.packC=p.value;break;
    case Springs:a.stiffness=p.value*.01;break;
    case Dampers:a.damping=p.value*.01;return;
    case Grip:a.grip=p.value*.01;return;
    case Strength:a.yield=p.value*.01;break;
    default:return;
    }
    // A changed mass or cold pressure needs a newly balanced chassis.
    // These controls are only offered for a reproducible fresh start.
    auto closed=car.state.bridges.closed;
    auto worked=s.worked?std::make_unique<soil::Bed>(car.state.soil):nullptr;
    car.place(launch.p,launch.yaw,v);
    if(worked)car.state.soil=*worked;
    car.state.bridges.closed=closed;
}

struct Instrument {
    Measures& m;
    builder::Pass lane{};
    V last,brakeStart{},heading{};
    double previousSpeed=0.,origin=0.,brakePoint=-1.,brakeTime=0.,launch=-1.;
    int target=-1,from=0;
    double beforeWork=0.,beforeImpulse=0.;
    explicit Instrument(Measures& out,const Car& c,int id):m(out),last(c.state.body.p),previousSpeed(norm(c.state.v)),target(id){
        if(auto* def=markerDef(c.spec.road,target);def&&def->movableTest())
            m.targetKg=def->mass()*c.spec.road.massFactor(*def);
        else target=-1;
        m.top=previousSpeed*3.6;
    }
    void sample(const Car& c,const Recording& rec,Controls command,int i){
        const auto& a=c.state;
        if(target>=0){
            auto& cell=a.markers.bodies[target];
            m.targetSpeed=max(m.targetSpeed,3.6*norm(cell.velocity.value()));
            bool found=false;
            for(int j=0;j<a.driven.count;++j)if(a.driven.ids[j]==target){
                found=true;
                const auto& face=a.driven.faces[j];
                if(face.depth>m.squeeze){
                    m.squeeze=face.depth;m.squeezePeak=i+1;
                    m.targetAt=a.shell.impactFrame.episodeAt;
                }
                // Work is signed. A second touch may return energy,
                // or the rolling wheel may do work after the panel.
                m.targetImpulse=beforeImpulse+face.impulse+face.rimImpulse;
                m.targetWork=beforeWork+face.work+face.rimWork;
            }
            if(!found){beforeImpulse=m.targetImpulse;beforeWork=m.targetWork;}
        }
        if(a.bundles.touched){
            const bundles::Reading q(a.bundles);
            if(q.peak>m.stackTravel){m.stackTravel=q.peak;m.stackPeak=i+1;}
            m.stackShear=max(m.stackShear,q.shear);
            m.stackWork=q.work;m.stackLoss=q.damping;m.stackStop=q.stops;
        }
        if(c.spec.road.track.enabled){
            bool measuring=!lane.done();
            int previous=lane.recovery.attempts;
            lane.tick(c);
            if(measuring)m.maxHeading=max(m.maxHeading,abs(angle(a.body.r.a))/deg);
            auto& view=lane.recovery;
            if(view.last>=0){
                if(m.firstPlate<0&&i>=from&&view.attempts>previous){
                    m.firstPlate=view.last;
                    m.kickAt=view.at[view.last].when;
                    m.kickSpeed=view.at[view.last].speed;
                }
                if(m.firstPlate>=0){
                    auto& q=a.shuttles.slides[m.firstPlate];
                    if(m.kickAt==q.when){
                        m.kickImpulse=q.rear;m.kickJ=q.work;
                        const auto& move=view.at[m.firstPlate];
                        m.selectedPeak=move.yaw;m.selectedOffset=move.offset;
                        if(measuring&&view.last==m.firstPlate&&m.initialMove<0.&&m.saveTime<0.&&
                           abs(command.steer)>slide::deadband){
                            m.initialMove=view.attempts>previous?0.:a.clock-m.kickAt;
                            m.direction=sign(command.steer);
                        }
                        if(move.saved>0.)m.saveTime=move.saved;
                    }
                }
                m.slideSaves=view.catches;
            }
            m.tally=lane.tally;m.eight=lane.eight;m.lane=lane.total;
            if(!m.firstPin&&m.tally.pins())m.firstPin=i+1;
            if(!m.firstDrum&&m.tally.drums())m.firstDrum=i+1;
            if(a.markers.count){
                int moved=0;
                builder::placed(c.spec.road.track).each([&](int k){moved+=a.markers.displaced(k);});
                if(moved&&m.firstObject<0.)m.firstObject=(i+1)*spec::tick;
                m.moved=moved;
            }
        }
        for(int j=0;j<4;++j){
            auto& t=a.soil.tires[j];
            if(t.loss>0){
                m.depth[j/2]+=t.depth;
                m.contacts[j/2]++;
            }
        }
        auto& shell=a.shell;
        auto& frame=shell.impactFrame;
        double now=i*spec::tick;
        if(i==from)origin=m.path;
        if(i>=from&&command.brake>=.10&&previousSpeed>=3.&&brakePoint<0){
            m.appliedAt=now;m.beforeBrake=m.path-origin;
            brakePoint=m.path;brakeTime=now;brakeStart=last;
            heading=unit((a.body.p-last).flat(),X);
            m.brakeFrom=previousSpeed*3.6;
        }
        if(i==0&&previousSpeed>.28)launch=-2.;
        if(launch==-1.&&command.power>.04)launch=now;
        double speed=norm(a.v);
        m.path+=norm(a.body.p-last);last=a.body.p;m.exit=speed*3.6;
        m.top=max(m.top,m.exit);m.elapsed=now+spec::tick;
        if(m.launchTime<0&&launch>=0&&m.exit>=100.)m.launchTime=m.elapsed-launch;
        if(brakePoint>=0&&m.stop<0){
            m.swerve=max(m.swerve,abs(dot(last-brakeStart,left(heading))));
            if(speed<=1./3.6){
                m.stop=m.path-brakePoint;
                m.stopTime=m.elapsed-brakeTime;
            }
        }
        m.energy+=a.ev.dc*(spec::tick/3600.);
        m.peakPower=max(m.peakPower,a.ev.dc*.001);
        m.regen+=max(0.,-a.ev.dc)*(spec::tick/3600.);
        m.peakBraking=max(m.peakBraking,-a.ev.dc*.001);
        for(auto& motor:a.ev.motor)m.axleRPM=max(m.axleRPM,abs(motor.shaft)*spec::rpm);
        for(int j=0;j<2;j++){
            const auto& l=a.wheels[j*2];const auto& r=a.wheels[j*2+1];
            if(l.detached||r.detached)continue;
            m.axleSpread[j]=max(m.axleSpread[j],abs(l.omega-r.omega)*spec::rpm);
            m.clutchNm[j]=max(m.clutchNm[j],abs(l.drive-r.drive)*.5);
        }
        m.field.sample(c);
        auto spin=rec.channels(i+1,telemetry::Spin);
        auto scrub=rec.channels(i+1,telemetry::Scrub);
        auto grip=rec.channels(i+1,telemetry::Grip);
        auto aids=rec.channels(i+1,telemetry::Aids);
        auto film=rec.channels(i+1,telemetry::Film),hydro=rec.channels(i+1,telemetry::Hydro);
        auto tread=rec.channels(i+1,telemetry::Tread);
        if(a.bridges.touched&&tilt::bounds(a.body.p,5.)){
            for(float v:rec.channels(i+1,telemetry::FloorSpeed))m.floorSpeed=max(m.floorSpeed,abs(double(v)));
            for(float v:rec.channels(i+1,telemetry::DeckTorque))m.shaftTorque=max(m.shaftTorque,abs(double(v)));
        }
        m.flooded+=speed>=1.&&*std::max_element(film.begin(),film.end())>=2.;
        m.waterSplit=max(m.waterSplit,abs(double(hydro[0])-hydro[1]));
        for(int w=0;w<4;++w){
            if(!a.wheels[w].detached)m.minTread=min(m.minTread,double(tread[w]));
            m.film=max(m.film,double(film[w]));m.waterLoss=max(m.waterLoss,double(hydro[w]));
            m.peakSpin=max(m.peakSpin,abs(double(spin[w])));
            m.peakScrub=max(m.peakScrub,abs(double(scrub[w])));
            m.peakGrip=max(m.peakGrip,double(grip[w]));
            m.peakRotor=max(m.peakRotor,a.wheels[w].brake.rotor);
            auto& t=a.wheels[w].tire;
            m.endKPa[w]=t.kPa;
            m.minPressure=min(m.minPressure,t.kPa);
            m.peakSkin=max(m.peakSkin,t.hottest());
            m.peakGas=max(m.peakGas,t.gas);
            m.leak=max(m.leak,t.outflow());
        }
        m.cut+=aids[0]>.5f;m.relief+=aids[1]>.5f;m.stability+=aids[2]>.5f;
        m.peakSeat=max(m.peakSeat,double(rec.channels(i+1,telemetry::Seat)[3]));
        if(shell.contact>1000&&m.firstHit<0){
            m.firstHit=now;m.impactSpeed=previousSpeed*3.6;
        }
        if(shell.contact*.001>m.force){m.force=shell.contact*.001;m.peakAt=i+1;}
        m.crush=max(m.crush,frame.peakDisplacement*1000.);
        m.impulse+=shell.contact*spec::tick;
        previousSpeed=speed;
    }
};
}
const Dial& dial(Factor factor){return controls[factor];}
builder::Track altered(builder::Track road,int index){
    if(index==2)return builder::flipped(road);
    if(index==clearProps||index==noBalls||index==wideGates){
        for(int i=0;i<builder::count;i++){
            auto p=road.props(i);
            if(index==clearProps||(index==noBalls&&builder::ball(p)))road.setProps(i,builder::Props::Empty);
            if(index==wideGates&&builder::gate(p))road.setProps(i,builder::Props::Wide);
        }
        return road;
    }
    for(int i=0;i<builder::count;i++){
        auto& m=road.bays[i];
        if(index==1||index==6+i){m.shape=builder::Shape::Flat;m.level=0;m.cover=0;}
        else if(index==3)m.left=m.right=uint8_t(Surface::Dry);
        else if(index==4)m.right=m.left;
        else if(index==5)m.left=m.right;
        else if(index==14)m.left=m.right=uint8_t(Surface::Wet);
        else if(index==15)m.left=m.right=uint8_t(Surface::Ice);
        else if(index==16)m.left=m.right=uint8_t(Surface::Gravel);
        else if(index==noFans)m.flow(0);
        else if(index==swapFans)m.flow(-m.air());
        else if(index==lowFans)m.flow(m.air()/2);
        else if(m.shape==builder::Shape::Rollers){
            if(index==lockBelts){m.shape=builder::Shape::Flat;m.level=0;}
            if(index==allBelts)m.level=9;
            if(index==heavyBelts)m.level=rollers::ballast;
        }
        else if(m.shape==builder::Shape::Kick){
            if(index==lockPlates){m.shape=builder::Shape::Flat;m.level=0;}
            if(index==reverseKicks)m.level=-m.level;
            if(index==halfTravel)m.level=(m.level<0?-1:1)*((abs(int(m.level))+1)/2);
        }
        else if(index==firmBeds&&m.shape==builder::Shape::Bed)m.shape=builder::Shape::Firm;
        else if(index==firmBeds&&m.cover)m.cover|=builder::Bay::hard;
        if(!m.acceptsCover())m.cover=0;
    }
    return road;
}
bool Source::available(Factor f)const{
    if(f<ABS||f>=Count)return false;
    if(f==LineOffset)return fresh&&approachLine::available(lane);
    if(f==Puncture)return event>=0&&event<ticks;
    if(f==Curb)return curb;
    if(f==Metering)return decks;
    if(timing(f))return lastChange(f)>0;
    if(f==TargetMass)return target>=0;
    if(f==TireStacks)return stacks;
    if(f==LaneShape)return fresh&&lane==Location::Custom&&spec.road.track.enabled;
    if(f==DriveUnits||f==LimitedSlip||f==Fitment)return fresh&&spec.load.study==Study::None;
    if(f==Conditions)return onSite(spec.road);
    return fresh||f<=Chill||f==Wind||f==Dampers||f==Grip;
}
double Source::original(Factor f)const{
    switch(f){
    case SteerTime:case PedalTime:case LaneShape:return 0.;
    case TireStacks:return yielding(spec.road)?1.:0.;
    case TargetMass:return spec.road.objectWeight();
    case LineOffset:return offsetCM;
    case Metering:return spec.road.deckDamping();
    case DriveUnits:return int(spec.load.drive.motors());
    case LimitedSlip:return int(spec.load.drive.clutches());
    case Conditions:return int(spec.road.weather);
    case Fitment:return spec.load.tires.index();
    case Puncture:return 0.;
    case TreadDepth:return spec.load.tenths()*.1;
    case Hardware:return int(spec.load.kit.type);
    case Height:return spec.load.kit.trim;
    case Curb:return leftCurb(spec.road)*1000.;
    case EntrySpeed:return start.flying*3.6;
    case Pressure:return spec.coldKPa;
    case Ballast:return spec.load.ballast;
    case Air:return spec.road.air;
    case Wind:return spec.road.wind.y;
    case Charge:return spec.initialSOC*100.;
    case Pack:return spec.packC;
    case Springs:return spec.stiffness*100.;
    case Dampers:return spec.damping*100.;
    case Grip:return spec.grip*100.;
    case Strength:return spec.yield*100.;
    default:return enabled(f,first.flags)?1.:0.;
    }
}
double Source::suggested(Factor f)const{
    auto& c=dial(f);
    if(f==Fitment){
        if(spec.load.tires!=TireSet{})return 0.;
        if(spec.road.weather==Weather::Frost||lane==Location::IceGrade||lane==Location::SplitGrade||
           lane==Location::Descent||lane==Location::Ice)return int(Compound::Studded);
        if(spec.road.weather==Weather::Snow||lane==Location::SnowGrade)return int(Compound::Winter);
        if(lane==Location::ShaleGrade||lane==Location::Ruts||lane==Location::Garden||
           lane==Location::Articulation)return int(Compound::Trail);
        return int(Compound::Track);
    }
    if(f==LaneShape){
        if(worked)return freshGround;
        if(spec.road.track.windy())return noFans;
        if(plates())return lockPlates;
        if(belts())return lockBelts;
        if(spec.road.track.objects)return builder::Goals(spec.road.track).balls?noBalls:clearProps;
        if(soil::uses(spec.road.track))return firmBeds;
        for(int i=1;i<int(laneChoices.size());++i)if(different(f,i))return i;
        return 0.;
    }
    if(f==LineOffset){
        if(offsetCM)return 0.;
        if(lane==Location::Dock)return approachLine::dockPost;
        if(lane==Location::Pole||lane==Location::EdgeRight)return -45.;
        if(lane==Location::Garden||lane==Location::Articulation||lane==Location::Ruts||lane==Location::Rollers)return 40.;
    }
    if(f==EntrySpeed&&start.flying>0.){
        double v=original(f);
        return (v>160.?std::floor(.8*v/5.):std::ceil(1.2*v/5.-.002))*5.;
    }
    return abs(original(f)-c.first)>.01?c.first:c.second;
}
bool Source::different(Factor f,double value)const{
    if(timing(f))return value!=0.&&timingFrom>=0&&lastChange(f)>timingFrom&&
        value>=dial(f).lo&&value<=dial(f).hi&&std::fmod(value,2.)==0.;
    if(f==Puncture)return available(f)&&value>=1.&&value<=8.&&value==std::floor(value);
    if(f==LaneShape)return available(f)&&value>0.&&value<laneChoices.size()&&value==std::floor(value)&&
        (worked?value==freshGround:value!=freshGround&&altered(spec.road.track,int(value))!=spec.road.track);
    return f>=ABS&&f<Count&&available(f)&&((varied&dial(f).bit)||abs(value-original(f))>1.e-6);
}
void Source::read(const Recording& inputs,library::Label label,const Marker* lesson,int cursor){
    *this={};
    auto c=std::make_unique<Car>();
    inputs.seek(*c,0);
    spec=c->spec;
    // Do not change the mass of anything in flight or under load in
    // the initial frame. A historic impulse-only drive stays historic.
    if(spec.road.contactLaw&&!inputs.initial().markers.count&&!inputs.initial().driven.count)
        target=inputs.firstTarget();
    soft=inputs.hasRuts();
    worked=label.loc==Location::Custom&&inputs.initial().soil.touched&&soil::uses(spec.road.track);
    decks=inputs.hasDecks()&&!inputs.initial().bridges.closed&&archOpen(spec.road);
    action=clamp(inputs.firstDrive(),0,max(0,inputs.size()-1));
    first=inputs.applied(action);ticks=inputs.size();
    event=cursor<0?action:clamp(cursor,0,max(0,ticks-1));
    auto previous=inputs.applied(0);
    for(int i=0;i<ticks;i++){
        auto u=inputs.applied(i);
        varied|=first.flags^u.flags;
        if(u.steer!=previous.steer){
            if(!firstSteer)firstSteer=i;
            if(i>event&&!nextSteer)nextSteer=i;
            lastSteer=i;
        }
        if(u.power!=previous.power||u.brake!=previous.brake){
            if(!firstPedals)firstPedals=i;
            if(i>event&&!nextPedals)nextPedals=i;
            lastPedals=i;
        }
        previous=u;
    }
    // The thin pose strip is sufficient to detect a pass near the
    // changeable insert. It can be approached in either direction.
    // Avoid raising a new obstacle through a mid-drive starting pose.
    auto initial=c->frame().p;
    const auto& road=spec.road;
    if(testSite(road)&&!pg::original(road)&&
        (abs(initial.x-1125.3)>7.8||abs(initial.y-390.)>7.)){
        for(int i=0;i<ticks;i+=10){
            auto p=inputs.poseAt(i).pose.p;
            if(abs(p.x-1125.3)<=6.8&&abs(p.y-390.)<=5.){curb=true;break;}
        }
    }
    if(archOpen(road)&&!inputs.initial().bundles.touched){
        stacks=inputs.hasStacks();
        // A pre-1.76 recording on the fixed layout has no movement
        // samples. Offer the comparison near any post, from either side.
        if(!stacks&&fixedStacks(road)){
            const auto& yard=site();
            for(int i=0;i<ticks&&!stacks;i+=10){
                V p=inputs.poseAt(i).pose.p;
                for(int id:yard.bundles)if(gap(p,yard.objects[id].center)<5.5){stacks=true;break;}
            }
        }
    }
    if(inputs.initial().tick||label.loc>=Location::Count)return;

    // Recognize a launch by reproducing the entire first state, never by
    // position alone. A tow or a rolling checkpoint can have old damage.
    const double speed=norm(c->state.v);
    auto match=[&](Marker at,double v){
        if(abs(v-speed)>1.e-7)return false;
        c->place(at.p,at.yaw,v);
        c->state.bridges.closed=inputs.initial().bridges.closed;
        if(worked)c->state.soil=inputs.initial().soil;
        if(c->state!=inputs.initial())return false;
        fresh=true;start=at;start.flying=v;return true;
    };
    if(lesson&&match(*lesson,lesson->flying))return;
    auto m=pg::start(label.loc);
    // The line is implicit in the launch pose. Recreate it from a
    // discrete station offset and require an exact state match as above.
    if(!lesson&&label.trial<0&&onSite(road)&&approachLine::available(label.loc)){
        double y=dot(initial-m.p,left(heading(m.yaw)));
        if(abs(y)<=(approachLine::span(label.loc)+1)*.01){
            int cm=approachLine::normalize(label.loc,int(std::round(y*100.)));
            auto at=approachLine::approach(label.loc,cm);
            if(label.loc==Location::Custom&&rollers::stand(road.track)&&abs(initial.x-rollerStart)<1.)
                at.p.x=rollerStart;
            if(match(at,at.flying)||match(at,std::round(speed*3.6)/3.6)){
                lane=label.loc;offsetCM=cm;return;
            }
        }
    }
    if(match(m,m.flying)||match(m,std::round(speed*3.6)/3.6))return;
    if(label.loc==Location::Gap&&match(m,27.))return; // Old 97.2 km/h rolling preset.
    if(apron::contains(label.loc)&&apron::ballEvent(apron::index(label.loc))){
        int step=int(std::round(angle(inputs.initial().body.r.a)/(.25*deg)));
        auto aim=apron::approach(label.loc,step);
        if(match(aim,aim.flying)||match(aim,std::round(speed*3.6)/3.6))return;
    }
    // A watch-only replay may have come from the challenge browser.
    for(int i=0;i<series::count;i++){
        auto& t=series::task(i);
        if(t.area==label.loc&&match(t.spawn,t.speed))return;
    }
}

void StudyResult::Focus::compare(const Recording& a,const Recording& b,int t){
    auto before=a.channels(t,group),after=b.channels(t,group);
    // Compare channels with the same unit, in the chosen physical group.
    // Total tire support in Strike would otherwise swamp the metal contact.
    for(int lane=0;lane<(group==telemetry::Strike?1:4);++lane){
        double change=abs(double(before[lane])-double(after[lane]));
        if(change>difference){difference=change;channel=lane;tick=t;}
    }
}

Status run(const Source& base,Request request,const Recording& inputs,Recording& output,
           StudyResult& result,library::Progress& progress){
    if(&output==&inputs||inputs.size()<2||inputs.size()!=base.ticks||
       request.factor<ABS||request.factor>=Count)return Status::Unavailable;
    auto& d=dial(request.factor);
    auto v=request.value;
    bool acceptable=request.factor==LineOffset?
        (abs(v)<=approachLine::span(base.lane)&&std::fmod(v,approachLine::increment(base.lane))==0.):
        v>=d.lo&&v<=d.hi;
    if(!base.available(request.factor)||!acceptable||((d.bit||request.factor==TireStacks)&&v!=0.&&v!=1.))
        return Status::Unavailable;
    if(((request.factor==DriveUnits||request.factor==LimitedSlip||request.factor==Hardware||request.factor==Fitment||
         request.factor==Conditions||request.factor==LaneShape||request.factor==Puncture)&&v!=std::floor(v))||
        (request.factor==TreadDepth&&abs(v*10.-std::round(v*10.))>1.e-6)||
        ((request.factor==Height||request.factor==Metering||request.factor==TargetMass)&&std::fmod(v,d.step)!=0.))return Status::Unavailable;
    const bool retime=timing(request.factor);
    if(retime&&(base.timingFrom<0||base.timingFrom>=base.ticks-1||
       (v!=0.&&!base.different(request.factor,v))))return Status::Unavailable;
    static_assert(spec::tick==.002);
    const int delay=retime?int(v/2.):0;
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    inputs.seek(*a,0);*b=*a;
    if(a->spec!=base.spec)return Status::Mismatch;
    if(request.factor==LaneShape&&v!=0.&&!base.different(LaneShape,v))return Status::Unavailable;
    if(!d.bit&&!retime&&base.different(request.factor,v))configure(*b,base,request);
    output.begin(*b);
    result={};
    const int count=inputs.size();
    progress.total=count;
    Instrument original(result.a,*a,base.target),variant(result.b,*b,base.target);
    if(retime)original.from=variant.from=base.timingFrom;
    result.ticks=count;
    result.focus.group=d.plot;
    if(base.soft&&(request.factor==LaneShape||request.factor==Pressure||request.factor==LineOffset))
        result.focus.group=telemetry::Rut;
    if(request.factor==LineOffset&&(base.lane==Location::Split||base.lane==Location::SplitGrade))
        result.focus.group=telemetry::Grip;
    if(request.factor==LineOffset&&base.spec.road.weather==Weather::Downpour&&
       (base.lane==Location::Wet||base.lane==Location::Straight))result.focus.group=telemetry::Hydro;
    const bool plates=request.factor==LaneShape&&base.plates()&&changePlates(v);
    if(request.factor==LaneShape&&base.belts()&&v>=lockBelts&&v<=heavyBelts)result.focus.group=telemetry::BeltSpeed;
    if(plates)result.focus.group=telemetry::Scrub;
    // A single ball has an unambiguous counterpart after a wind edit.
    // Copy its geometry before the two runs can evict a cached layout.
    int ball=-1;
    LooseMarker start{};
    if(request.factor==LaneShape&&changeFans(v)){
        result.focus.group=telemetry::WindForce;
        const auto& track=base.spec.road.track;
        if(track.enabled&&builder::Goals(track).balls==1)
            for(int j=0;j<builder::count;++j)if(builder::ball(track.props(j))){
                ball=builder::LaneObjects::id(j);
                start=builder::placed(track).at(ball);
                result.flight.resize(StudyResult::points);
                break;
            }
    }
    auto centre=[&](const Car& c){
        auto pose=c.state.markers.pose(start,ball);
        return pose.p+pose.r.c*start.balance();
    };
    const bool impacts=request.factor==EntrySpeed||request.factor==LineOffset;
    StudyResult::Focus impact{telemetry::Strike},grip{telemetry::Grip};
    int sample=0;
    for(int i=0;;i++){
        if(!progress.next(i))return Status::Cancelled;
        V first=a->frame().p,second=b->frame().p;
        StudyResult::Pair pair{};
        if(ball>=0){
            pair={centre(*a),centre(*b)};
            double d=gap(pair.a,pair.b);
            if(d>result.flightGap){result.flightGap=d;result.flightTick=i;}
        }
        while(sample<StudyResult::points&&(sample*count+(StudyResult::points-1)/2)/(StudyResult::points-1)<=i){
            if(ball>=0)result.flight[sample]=pair;
            result.line[sample++]={first,second};
        }
        double delta=gap(first,second);
        if(delta>result.separation){result.separation=delta;result.separatedAt=i;}
        if(i==count)break;
        auto u=inputs.applied(i);
        inputs.play(*a,i);
        uint32_t pulse=request.factor==Puncture&&i==base.event?Controls::failure(int(v)):0;
        auto alt=u;
        if(retime){
            int src=inputIndex(i,base.timingFrom,count,delay);
            auto channel=request.factor==SteerTime?Recording::Channel::Steering:Recording::Channel::Pedals;
            output.recordTimed(*b,inputs,i,src,channel);
            alt=output.applied(i);
            if(alt!=u){
                if(result.firstChanged<0)result.firstChanged=i;
                result.lastChanged=i;++result.movedSamples;
            }
        }else output.recordVariant(*b,inputs,i,d.bit,(v>.5)==(request.factor==Chill),pulse);
        if(!a->healthy()||!b->healthy())return Status::Invalid;
        original.sample(*a,inputs,u,i);variant.sample(*b,output,alt,i);
        // For a plate study go to tire slip during the actual stroke.
        // Later collisions with the gate can cause a much larger spike.
        if(!plates||(result.a.firstPlate>=0&&a->state.clock-result.a.kickAt<kick::strike+.04)||
                     (result.b.firstPlate>=0&&b->state.clock-result.b.kickAt<kick::strike+.04))
            result.focus.compare(inputs,output,i+1);
        if(impacts)impact.compare(inputs,output,i+1);
        if(d.plot==telemetry::Hydro)grip.compare(inputs,output,i+1);
    }
    if(impacts&&impact.difference>=10.)result.focus=impact;
    if(d.plot==telemetry::Hydro&&result.focus.difference<.2)result.focus=grip;
    if(result.focus.difference==0.)result.focus.tick=result.separation>.001?result.separatedAt:base.action;
    auto alignment=[&](Measures& m,const Car& car){
        const auto belts=rollers::Reading(car.state.drums);
        m.beltPeak=belts.peak;m.beltWork=belts.work;m.beltLoss=belts.loss;
        auto& bed=car.state.soil;
        m.rut=bed.deepest*soil::quantum;
        m.bank=bed.highest*soil::quantum;
        m.settled=bed.settledLitres();
        if(car.state.bridges.touched)for(int j=0;j<tilt::count;j++){
            auto& prev=inputs.initial().bridges.at[j];auto& now=car.state.bridges.at[j];
            m.dissipated+=now.damping-prev.damping;
            m.stops+=now.stops-prev.stops;
        }
        for(int i=0;i<4;i++){
            const auto& wheel=car.state.wheels[i];
            m.attached[i]=!wheel.detached;
            m.toe[i]=staticToe(wheel,i);
            m.flat=max(m.flat,wheel.tire.flatSpot());
            if(i<2)m.tie[i]=wheel.damage.tie*1000.;
        }
        m.sideOffset=dot(car.frame().p-result.line.front().a,left(unit(inputs.poseAt(0).pose.r.a.flat(),X)));
    };
    alignment(result.a,*a);alignment(result.b,*b);
    result.original=a->hash();result.modified=b->hash();
    result.a.damage=a->damage()*100.;
    result.b.damage=b->damage()*100.;
    inputs.seek(*a,count);
    if(result.original!=a->hash())return Status::Mismatch;
    progress.done=count;
    return Status::Ready;
}
} // namespace pg::variation
