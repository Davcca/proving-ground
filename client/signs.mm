#include "pass_map.hpp"
#include "rear.hpp"
#include "course.hpp"
#include "interventions.hpp"
#include "telemetry.hpp"
#include "contact_patch.hpp"
namespace pg::art {
using namespace ui;
namespace {
// Original condensed lettering for the demo car. Paths follow the
// centre of each raised stroke in plate texture coordinates.
void character(CGContextRef c,char g){
    auto start=[&](double x,double y){CGContextMoveToPoint(c,x,y);};
    auto line=[&](double x,double y){CGContextAddLineToPoint(c,x,y);};
    auto bend=[&](double x,double y,double u,double v,double a,double b){
        CGContextAddCurveToPoint(c,x,y,u,v,a,b);
    };
    switch(g){
        case 'E':start(38,0);line(3,0);line(3,76);line(39,76);start(2,37);line(34,37);break;
        case 'P':start(3,81);line(3,0);line(20,0);bend(31,0,36,6,36,16);line(36,24);
            bend(36,34,30,40,20,40);line(4,40);break;
        case 'G':start(36,16);bend(36,5,30,0,18,0);bend(7,0,1,6,1,17);line(1,59);
            bend(1,71,7,76,19,76);bend(30,76,36,70,36,60);line(36,42);line(18,42);break;
        case '1':start(3,18);line(21,0);line(21,76);start(5,76);line(37,76);break;
        case 'V':start(-1,-4);line(16,76);line(22,76);line(40,-4);break;
        case 'L':start(3,-5);line(3,76);line(39,76);break;
        case '3':
            start(0,0);line(36,0);line(36,5);line(14,32);
            line(21,32);bend(31,32,36,39,36,48);line(36,58);
            bend(36,70,30,76,18,76);bend(7,76,0,70,0,60);break;
        case '2':
            start(0,17);bend(0,5,7,0,18,0);bend(30,0,36,6,36,16);
            line(36,21);bend(36,30,30,36,21,46);line(0,71);line(0,76);line(41,76);break;
        case '6':
            start(29,-2);line(5,37);bend(1,43,0,46,0,51);line(0,60);
            bend(0,70,7,76,18,76);bend(29,76,36,70,36,60);line(36,51);
            bend(36,41,30,35,20,35);bend(14,35,9,36,3,41);break;
        case 'R':
            start(3,81);line(3,0);line(19,0);bend(30,0,36,5,36,15);line(36,23);
            bend(36,33,30,39,20,39);line(4,39);start(19,39);line(38,79);break;
    }
}
void registration(const char* label){
    auto c=ctx();
    rect(0,0,512,128,0x151719);
    rect(3,3,506,122,0xe5e6e3,1,7);
    rect(5,5,502,118,0xf5f4ee,1,6);
    rect(6,6,44,116,0x153b82,1,4);
    rect(42,6,10,116,0x153b82);
    border(7,7,498,114,0x202126,1,5,3.8);
    for(int k=0;k<12;k++)circle(29+13*cos(2*pi*k/12),39+15*sin(2*pi*k/12),1.69,0xffd74c);
    text("CZ",29,87,20,white,Bold,.5);
    // Shallow rolled edge around the ink. The two round pressing marks
    // are intentionally blank on this fictional registration.
    for(int k:{-1,1}){
        circle(249,64+22*k,17.4,0xb6b6b0);
        circle(249,63+22*k,16.3,0xf9f8f2);
        circle(249,64+22*k,14.4,0xe4e5e1);
    }
    Scope base;
    CGContextSetLineJoin(c,kCGLineJoinRound);
    CGContextSetLineCap(c,kCGLineCapButt);
    auto pass=[&](double y,double width,RGB tint){
        Scope row(70,y);
        CGContextSetLineWidth(c,width);
        [color(tint) setStroke];
        for(auto g=label;*g;++g){
            if(*g==' '){CGContextTranslateCTM(c,37,0);continue;}
            character(c,*g);
            CGContextStrokePath(c);
            CGContextTranslateCTM(c,57,0);
        }
    };
    pass(27.5,12.5,0xa3a5a3);
    pass(24.,12.,0xffffff);
    pass(26.,10.4,0x171a1d);
}
}


void prepareSigns(Bitmap& out){
    constexpr const char* labels[]={
        "STRAIGHT","SKIDPAD","RIDE TEST","GRADES","SURFACES","IMPACT",
        "PROVING GROUND","CIRCUIT","GRIP","GARAGE","RETURN","400 M","PITS","START",
#if defined(PG_PUBLIC_BUILD)
        "PG","EV 01","PG1 26EV","DUAL MOTOR",
#else
        "TESLA","MODEL 3","EL3 26LR","DUAL MOTOR",
#endif
        "235 / 45 R18","TOURING  EV","50","100","200","300","STOP",">",">",
        "CHICANE","10 %","30 %","RIDE TEST","ICE","IMPACT","SLOW","DYNAMICS","CURVE","WET","SPRINT","BRAKE",
        "APPROACH","MEASURE","RUNOFF","CURB","ROLLOVER","BUMP","JUMP","POLISHED","CAUTION","5 %","20 %","SPLIT",
        "STOP BOX","PIT LANE","POWER","SENSOR","CLOSED","CONTROL","PROVING GROUND","INFIELD","TRACK","LIMIT","PG","SPEED",
        "QUARRY","20%   ASPHALT","20%   WET","20%   GRAVEL","20%   SNOW","20%   ICE","20%   SPLIT",
        "MUD RUTS","ROCK GARDEN","AXLE TEST","COMPRESSION","ICE BOWL","FORD","SHORT RALLY",
        "LANE CHANGE","SLALOM","TABLETOP","LONG JUMP","GRAVEL S", "CONTAINERS","CLEARANCE","LOADING","GRAVEL","DESCENT","SUMMIT","LANDING","SLOW","RETURN",
        "CLEAN SWEEP","CHAIN REACTION","SPOT KICK","CURLING","PICK A SIDE","BOWLING","HIGH LOOP","NORTH PASS","HAIRPIN","TIMBER RUN","TIMBER RUN","TIMBER RUN",
        "WINTER   EV","STUDDED","TRAIL   AT","TRACK   R"};
    static_assert(std::size(labels)<=boardCols*boardRows);
    static_assert(std::size(labels)==int(Sign::Count)+TireSet::count-1);
    out.draw([&]{
        for(int i=0;i<int(std::size(labels));i++){
            Scope board((i%boardCols)*512,(i/boardCols)*128);
            auto id=Sign(i);auto label=labels[i];
            if(id==Sign::Brand||id==Sign::Model||id==Sign::RearName){
                text(label,256,61,id==Sign::Brand?82:61,0xe3e6e8,Bold,.5,id==Sign::Brand?40:10,1,478);
                continue;
            }
            if(id==Sign::Sidewall||id==Sign::WheelName||i>=int(Sign::Count)){
                text(label,256,61,87,0xeeeeee,Heavy,.5,5,1,466);continue;
            }
            if(id==Sign::Plate){registration(label);continue;}
            if(id==Sign::Left||id==Sign::Right){
                rect(0,0,512,128,0xf5f1e4);
                for(int k=0;k<4;k++){
                    double a=id==Sign::Left?-1:1;
                    double x=64.+128*k;
                    polygon({{x-58*a,0},{x+12*a,0},{x+61*a,64},{x+12*a,128},{x-58*a,128},{x-7*a,64}},0xe45521);
                }
                continue;
            }
            if(id==Sign::HighLoop){
                rect(0,0,512,128,0x1b2b36);
                rect(0,0,114,128,0xf5551f);
                text("H",57,64,76,0x172327,Heavy,.5);
                text(label,316,63,64,0xfffcf4,Black,.5,.5,1,345);
                continue;
            }
            if(id==Sign::Timber||id==Sign::TimberLeft||id==Sign::TimberRight){
                rect(0,0,512,128,0x263e34);
                rect(7,7,498,5,0xf4c26c);rect(7,116,498,5,0xf4c26c);
                if(id!=Sign::Timber){
                    double d=id==Sign::TimberLeft?-1.:1.;
                    double x=256.+d*184.;
                    polygon({{x+42.*d,64},{x+1.*d,22},{x+1.*d,48},{x-43.*d,48},
                             {x-43.*d,80},{x+d,80},{x+d,106}},0xffc054);
                    text(label,256.-d*57.,65,56,0xfffcf4,Black,.5,.5,1,349);
                    continue;
                }
                for(double x:{32.,68.,103.}){
                    double foot=x==68.?50.:71.;
                    RGB tone=x==68.?0xf7b849:0xf5ebcf;
                    polygon({{x-18,99},{x,foot-20},{x+18,99}},tone);
                    rect(x-3,99,6,9,tone);
                }
                text(label,313,65,56,0xfffcf4,Black,.5,.5,1,349);
                continue;
            }
            if(id==Sign::NorthPass){
                rect(0,0,512,128,0x123933);
                rect(9,8,494,4,0xc0e8d5);rect(9,116,494,4,0xc0e8d5);
                polygon({{20,93},{51,43},{65,64},{87,29},{129,93}},0xffc054);
                polygon({{73,51},{87,29},{101,51},{90,48},{86,55},{82,48}},0xfff8ea);
                text(label,314,63,54,0xfffcf4,Black,.5,.5,1,349);
                continue;
            }
            if(id>=Sign::Sweep&&id<=Sign::Bowl){
                rect(0,0,512,128,0x1b2b36);
                rect(0,0,104,128,0xfa7a25);
                text(fmt("A%d",int(id)-int(Sign::Sweep)+1),52,63,53,0x15232f,Heavy,.5);
                text(label,308,63,54,0xfffcf4,Black,.5,.5,1,365);
                continue;
            }
            bool warn=id==Sign::Hazard||id==Sign::Stop||id==Sign::Brake||id==Sign::Caution||id==Sign::Finish||id==Sign::Hairpin;
            bool light=i>=20&&i<=23;
            RGB bg=light?0xebeae1:warn?0xee5928:0x172327,fg=light?0x13181a:0xf3f1ea;
            rect(0,0,512,128,bg);
            if(i<6){
                rect(0,0,128,128,accent);
                text(string(1,char('A'+i)),64,63,89,white,Black,.5);
                text(label,321,62,59,fg,Heavy,.5,1,1,339);
            }else if(id==Sign::PG||id==Sign::TestLogo){
                emblem(26,35,58);text(label,101,64,43,fg,Heavy,0,-.8,1,387);
            }else{
                text(label,256,63,light?102:73,fg,Black,.5,2,1,453);
            }
        }
    });
}
namespace {
V dashMap(V p){return {239+p.x*.173,273-p.y*.173};}
void dashboardBase(Bitmap& map){
    map.draw([&]{
        Scope scale(0,0,map.width/600.);
        rect(0,0,600,370,0xf5f6f7);rect(223,0,377,320,0xe2e5e3);
        rect(0,317,600,53,0x15181c);rect(0,158,223,159,0xe9ebed);
        for(int i=0;i<4;i++)text(string(1,"PRND"[i]),54+i*39,24,17,0x7d848a,Bold,.5);
        text("km/h",113,135,17,0x53575c,Medium,.5);
        rect(18,156,187,4,0xc3c7c9,1,2);
        for(int s:{1,-1})stroke({{112+s*81.,317},{112+s*42.,174}},0xb6b9bd,3);
        rect(82,193,60,106,0x6d7680,.6,19);
        rect(84,193,56,104,0xfbfbfb,1,20);rect(87,210,50,73,0x242a31,1,16);
        rect(92,231,40,29,0x526372,1,6);
        for(int s:{1,-1}){
            rect(107+s*17,198,10,5,0xcbd6de,1,2);
            rect(107+s*18,287,10,5,0x812628,1,2);
        }
        // Static background shared by the live screen and still captures.
        rect(239,65,344,205,0xd1decb,1,10);
        for(auto& patch:site().patches)if(course::quarry.contains({patch.area.x,patch.area.y})){
            auto q=dashMap({patch.area.x,patch.area.y+patch.area.h});
            rect(q.x,q.y,patch.area.w*.173,patch.area.h*.173,0xb2c6c8,.35,1);
        }
        for(int i=0;i<int(Location::Count);i++){
            auto a=dashMap(starts[i].p);
            if(i==4){circle(a.x,a.y-8,20,0xc1c5c6);circle(a.x,a.y-8,13,0xe4e6e5);continue;}
            if(i==0||i==13)continue;
            if(starts[i].yaw!=0.)continue;
            double length=course::compact(Location(i))?32:i>=int(Location::Elk)?44:i<=3?291:i<=6||i==11?86:i==7?76:94;
            length=min(581.-a.x,length);
            rect(a.x,a.y-1.6,length,3.2,0xf9fafc,1,2);
        }
        std::vector<V> path;
        for(size_t i=0;i<site().route.size();i+=4)path.push_back(dashMap(site().route[i].p));
        stroke(path,white,11,1,true);stroke(path,0x397abb,6,1,true);
        text("Proving Ground",242,30,22,night,Bold);
        text("21°",27,344,25);text("A U T O",113,344,15,white,Medium);
#if defined(PG_PUBLIC_BUILD)
        text("E V    0 1",300,344,17,white,Medium,.5);
#else
        text("M O D E L   3",300,344,17,white,Medium,.5);
#endif
        text("21°",573,344,25,white,Regular,1);
        for(int i=0;i<3;i++)rect(464+8*i,349-6*i,5,5+6*i,0xcfd4d9,1,2);
    });
}
void dashCar(const State& a,bool blind,bool tireValues){
    constexpr RGB hot=0xbc5107,damage=0xbb2637;
    for(int i=0;i<4;i++){
        auto& wheel=a.wheels[i];
        if(wheel.detached&&!blind)continue;
        // Angles include the individual steering geometry and toe.
        // Rotate about the wheel centre on the downwards screen axis.
        V center{112.-32.*side(i),front(i)?222.:272.};
        V forward=rz(-wheel.angle)*Y;
        auto lo=center-forward*6.,hi=center+forward*6.;
        bool alert=!blind&&(wheel.tire.leak>0.||wheel.tire.kPa<190.);
        RGB ink=alert?(wheel.tire.kPa<38.?damage:hot):0x171b1e;
        stroke({lo,hi},ink,9.);
        circle(lo.x,lo.y,4.5,ink);
        circle(hi.x,hi.y,4.5,ink);
        if(!blind&&(alert||tireValues)){
            double bx=112.-70.*side(i),by=front(i)?210.:272.;
            rect(bx-25,by-17,50,35,alert?ink:0xe1e5e8,1,6);
            RGB color=alert?white:ink;
            text(fmt("%.0f",wheel.tire.kPa),bx,by-5,17,color,Bold,.5);
            text("kPa",bx,by+9,11,color,Medium,.5);
        }
    }
    if(blind)return;
    auto& parts=a.shell.impactFrame.parts;
    for(int i=0;i<4;i++){
        auto& panel=parts[int(Panel::LeftFront)+i];
        if(!panel.moving)continue;
        double s=-side(i);
        V base{112.+28*s,front(i)?229.:250.};
        if(panel.free){stroke({base,base+Y*18},damage,5.);continue;}
        double angle=clamp(panel.angle,0.,1.7);
        V edge=base+V{s*sin(angle),cos(angle)}*19.;
        stroke({base,edge},panel.failed?damage:hot,5.);
    }
    for(Panel id:{Panel::Hood,Panel::Deck}){
        auto& panel=parts[int(id)];
        if(!panel.moving)continue;
        double y=id==Panel::Hood?193.:297.;
        rect(94.,y-2.,36.,5.,panel.failed?damage:hot,1.,2.);
    }
    auto warning=[](const char* label,double x){
        rect(x-22,167,44,22,0xae4a04,1,6);
        text(label,x,178,15,white,Bold,.5);
    };
    DriveInterventions assist(a);
    if(assist.relief>.01)warning("ABS",43.);
    if(assist.cut>.01)warning("TC",181.);
}
// g-force in the body frame. Forward is up on the display and a positive
// lateral component points to the driver's left. The numbers remain
// unclipped when the dot reaches a ring.
void accelerationPage(const State& a){
    V center{331,164};
    double x=a.ev.filteredX/gravity,y=a.ev.filteredY/gravity;
    for(double r:{88.,44.})border(center.x-r,center.y-r,r*2,r*2,0xa0c0cb,.64,r,2.2);
    stroke({center-91.*X,center+91.*X},white,1.8,.46);
    stroke({center-91.*Y,center+91.*Y},white,1.8,.46);
    V force{-y,-x};
    V spot=center+cap(force,1.)*88.;
    RGB hue=norm2(force)>1.?0xffb54c:ice;
    stroke({center,spot},hue,4.);
    circle(spot.x,spot.y,11,0x151d27);
    circle(spot.x,spot.y,8.5,hue);
    text("1 g",center.x+74,center.y+87,19,muted,Medium,.5);
    auto reading=[](double t,double v,const char* label){
        text(label,447,t,18,muted,Bold);
        text(fmt("%+.2f g",std::abs(v)<.005?0.:v),447,t+38,30,white,Digits,0,0,1,135);
    };
    reading(94,x,"Forward");
    reading(182,y,"Left");
}
void tirePage(const State& a,int page,bool pools){
    constexpr RGB grey=0x40525e,orange=0xffbc57,coral=0xff8674,blue=0x84baff;
    constexpr const char* wheel[]={"FL","FR","RL","RR"};
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        double x=234.+181*(i%2),y=66.+104*(i/2);
        bool air=w.load<1.,off=w.detached;
        rect(x,y,172,96,0x22303c,1.,9);
        if(page==5){
            text(wheel[i],x+13,y+23,20,muted,Bold);
            text(off?"OFF":air?"LIFT":fmt("%.2f",.001*w.load),x+156,y+23,24,off?coral:air?orange:white,Digits,1);
            // Each column is one actual band. A full bar carries
            // the entire load of this wheel.
            for(int j=0;j<3;j++){
                patch::Sample b(w,i,j);double left=x+13+50*j;
                RGB hue=b.used>=.965?coral:b.used>=.80?orange:ice;
                rect(left,y+45,45,39,grey,.71,4);
                if(!b.planted)continue;
                double amount=39.*sat(b.share);
                rect(left,y+84.-amount,45,amount,hue,1.,min(4.,amount*.5));
            }
        }else if(page==1){
            V center{x+46,y+48};
            double limit=w.grip;
            V force=!off&&!air&&limit>1.?V{-w.fy,-w.fx}/limit:V{};
            double use=sat(norm(force));
            RGB tint=off?coral:air?orange:use>.97?coral:use>.8?orange:ice;
            border(center.x-33,center.y-33,66,66,0x7d93a3,1,33,2);
            stroke({center-31.*X,center+31.*X},grey,2);
            stroke({center-31.*Y,center+31.*Y},grey,2);
            if(!off&&!air){
                V spot=center+cap(force,1.)*33.;
                stroke({center,spot},tint,5.);
                circle(spot.x,spot.y,7.5,tint);
            }
            text(wheel[i],x+94,y+29,21,muted,Bold);
            text(off?"OFF":air?"LIFT":fmt("%.0f%%",use*100),x+94,y+63,26,tint,Digits,0,0,1,73);
        }else if(page==2){
            text(wheel[i],x+11,y+25,20,muted,Bold);
            if(off){text("OFF",x+153,y+40,26,coral,Bold,1);continue;}
            RGB hue=w.drive>=0?ice:blue;
            text(fmt("%+.0f",abs(w.drive)<.5?0.:w.drive),x+155,y+23,24,hue,Digits,1);
            text(fmt("%.0f",w.brake.actual),x+155,y+65,23,orange,Digits,1);
            for(double dy:{40.,81.})rect(x+13,y+dy,146,6,grey,1,3);
            rect(x+13,y+40,146*sat(abs(w.drive)/2400.),6,hue,1,3);
            rect(x+13,y+81,146*sat(w.brake.actual/2400.),6,orange,1,3);
        }else{
            RGB hue=off?coral:air?orange:w.load>9000?orange:ice;
            text(wheel[i],x+13,y+26,21,muted,Bold);
            text(off?"OFF":air?"LIFT":fmt("%.2f",.001*w.load),x+155,y+26,29,hue,Digits,1,0,1,103);
            if(!off){
                rect(x+13,y+48,145,8,grey,1,4);
                rect(x+13,y+48,145*sat(w.load/10000.),8,hue,1,4);
                if(pools){
                    telemetry::ContactWater patch(w);
                    text(fmt("%.1f mm",patch.film),x+13,y+76,19,white,Digits);
                    RGB alert=patch.loss>48.?coral:patch.loss>15.?orange:ice;
                    text(fmt("%.0f%%",patch.loss),x+156,y+76,19,alert,Digits,1);
                }else text(fmt("%+.0f mm",1000*w.q),x+154,y+76,21,white,Digits,1);
            }
        }
    }
}
void instruments(const State& a,int page,bool pools){
    rect(223,0,377,274,0x141d27);
    rect(223,274,377,43,0xe2e5e3);
    if(page==2){
        text("Drive",242,30,22,ice,Bold);
        text("Brake",309,30,22,0xffbc57,Bold);
        text("Nm",383,30,20,muted,Medium);
    }else{
        const char* title=page==5?"Tread load    kN":page==1?"Grip used":page==3?"Acceleration":pools?"kN   /   Film   /   Grip loss":"Wheel load    kN";
        text(title,242,30,23,white,Bold,0,0,1,226);
    }
    if(page==3)accelerationPage(a);
    else tirePage(a,page,pools);
}
}
void displayFace(Bitmap& face){dashboardBase(face);}
namespace {
void bridgeDisplay(const Car& car,int lane){
    const auto& a=car.state;
    const auto& bank=a.bridges;
    constexpr RGB mutedSteel=0x516272,navy=0x1d2b37,deck=0x0b6969;
    rect(223,0,377,266,0xe5e9e9);
    text("The Works",242,30,22,night,Bold);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];telemetry::DeckPoint point(bank,w);
        double x=234.+180.*(i%2),y=56.+80.*(i/2);
        bool on=point.id>=0;
        rect(x,y,174,74,on?white:0xd9dfe1,1,7);
        text(std::array{"FL","FR","RL","RR"}[i],x+13,y+20,17,mutedSteel,Bold);
        if(on){
            double slope=12.*point.degrees/8.;
            stroke({{x+51,y+22+slope},{x+81,y+22-slope}},deck,5.);
            circle(x+66,y+22,3.8,night);
            text(abs(point.degrees)<.05?"0.0°":fmt("%+.1f°",point.degrees),x+163,y+21,21,night,Digits,1);
            text(abs(point.speed)<.005?"0.00 m/s":fmt("%+.2f m/s",point.speed),x+87,y+52,22,abs(point.speed)>.65?0xb1430e:deck,Digits,.5);
        }else{
            bool grounded=w.load>60.&&!w.detached;
            text(w.detached?"Off":grounded?"Road":"Air",x+161,y+21,19,grounded?mutedSteel:0xac440a,Bold,1);
            text(fmt("%.1f kN",w.load*.001),x+87,y+52,22,mutedSteel,Digits,.5);
        }
    }
    rect(234,219,354,47,navy,1,7);
    string label,value;
    if(lane==0){
        auto m=car.metrics();
        double shift=works::balanceLine(m.mass)-m.center.y;
        label=shift<-.03?"Back to balance":"To balance";
        value=fmt("%.2f m",abs(shift));
    }else if(lane==1){
        label="Roll";
        value=fmt("%+.2f°",std::atan2(a.body.r.b.z,a.body.r.c.z)/deg);
    }else{
        double load=0.;
        for(auto& w:a.wheels)if(!w.detached)load=max(load,w.load);
        label="Heaviest tire";value=load<80.?"Air":fmt("%.1f kN",load*.001);
    }
    text(label,248,242,20,white,Bold);
    text(value,573,242,23,ice,Digits,1);
}
void loopDisplay(const Car& car){
    V at=car.state.body.p;
    auto& curve=arch::sections();
    loop::Loads loads(car);
    rect(223,0,377,266,0xe5e9e9);
    text("High Loop",242,30,22,night,Bold);
    auto point=[&](V p){
        return V{411.+clamp((p.x-curve[180].at.x)*2.22,-160.,160.),202.-p.z*2.22};
    };
    rect(240,197,342,10,0x8795a0,1,2);
    for(int half:{1,0}){
        std::vector<V> line;
        for(int i=180*half;i<=180*(half+1);i+=6)line.push_back(point(curve[i].at));
        stroke(line,white,16);stroke(line,half?0x2773b6:0x195d9a,9);
    }
    V p=point(at);
    circle(p.x,p.y,13,white);circle(p.x,p.y,9,0xe85614);
    rect(233,219,357,47,0x1d2b37,1,7);
    text(fmt("%.1f m",at.z),247,243,21,white,Digits);
    text(fmt("%.2f×",loads.weight),411,243,22,ice,Digits,.5);
    text(loads.planted?fmt("%d / 4",loads.planted):"AIR",574,243,21,loads.planted?white:ice,Digits,1);
}
}
static void passDisplay(const Car& car,const alpine::Reading& r,const alpine::Trip* trip,pace::Mode notes){
    constexpr RGB base=0x17242c,tint=0x57f7cd,sub=0xaac0c6;
    auto pose=car.frame();
    V center{324.,163.},origin=center+Y*43.;
    auto scale=mix(1.11,.586,smooth(4.,38.,norm(car.state.v)));
    rect(223,0,264,61,0xe2e5e3);
    text(r.trail?"Timber Run":"North Pass",239,30,22,night,Bold);
    if(trip&&(trip->running()||trip->resultCard())){
        auto val=trip->ice()&&!trip->finished()?fmt("%.0f m",trip->furthest):stamp(trip->seconds);
        text(val,476,30,20,0x236759,Digits,1.);
    }
    rect(235,55,352,216,base,1,10);
    passview::roads(r.fix,center,pose.p,angle(pose.r.a),scale,{89.,108.},43.,false,r.trail,hasTrail(car.spec.road.layout));
    circle(origin.x,origin.y,15.,white);
    circle(origin.x,origin.y,12.,0x1969df);
    polygon({origin-Y*10.,origin+V{8,7},origin+Y*4,origin+V{-8,7}},white);
    rect(412,69,1.3,188,white,.16);
    auto value=[&](int row,string label,string number,RGB tint){
        double y=80+66*row;
        text(label,431,y,16,sub,Bold);
        text(number,431,y+28,28,tint,Digits,0,-.8,1,143.);
    };
    double hot=passview::rotor(car);
    auto grade=abs(r.grade)<.0005?"0.0%":fmt("%+.1f%%",r.grade*100.);
    auto sheet=pace::read(car,r,notes);
    if(notes>=pace::Mode::Linked&&sheet.count){
        for(int i=0;i<sheet.count;++i){
            auto& c=sheet.next[i];
            double y=78.+64*i;
            text(i?"Then":"Next",426,y,16,sub,Bold);
            text(passview::range(c.metres),575,y,16.9,i?sub:tint,Digits,1);
            text(passview::word(c),426,y+27,23,i?0xf9d492:white,Bold,0,-.55,1,149.);
        }
        auto pace=passview::coaching(sheet);
        if(pace){
            RGB hue=sheet.urgent()?0xff9473:sheet.slowing?0xffc36e:tint;
            text(passview::action(sheet),426,206.,17.3,hue,Bold,0,0.,1.,148.);
            text(fmt("%d km/h",pace->kmh),426,236.,26,hue,Digits,0,-.72,1.,148.);
        }else value(2,"Hottest disc",fmt("%.0f °C",hot),hot>375.?0xffc36e:white);
        if(car.state.ev.cut)text("Drive disabled",239,293,18,0xb12a26,Bold);
        else if(pace&&pace->note.entry!=sheet.next[0].note.entry)
            text("For "+passview::word(*pace),239,293,18,0x9e4311,Bold,0,-.45,1.,226.);
        else{
            text(grade,239,293,19,0x236759,Digits);
            bool brakes=hot>375.;
            text(brakes?fmt("Disc %.0f°",hot):fmt("%.0f m",r.elevation),476,293,19,brakes?0x9e4311:night,Digits,1);
        }
    }else{
        value(0,"Elevation",fmt("%.0f m",r.elevation),white);
        value(1,"Grade",grade,tint);
        value(2,"Hottest disc",fmt("%.0f °C",hot),hot>375.?0xffc36e:white);
        if(car.state.ev.cut)text("Drive disabled",239,293,18,0xb12a26,Bold);
        else if(sheet.count){
            bool slow=passview::slowForSummit(car,r);
            text(slow?"Slow for turn":passview::word(sheet.next[0]),239,293,19,slow?0x9e4311:night,Bold,0,-.5,1,143.);
            text(passview::range(sheet.next[0].metres),476,293,19,0x236759,Digits,1);
        }else text(material(surfaceAt(car.spec.road,car.frame().p)).name,239,293,19,night,Bold);
    }
}
static void routeDisplay(const Car& car,const CabinRoute& trip){
    auto pose=car.frame();auto at=pose*V{1.37,0.,0.};
    double yaw=angle(pose.r.a),scale=mix(2.4,.74,smooth(4.,38.,norm(car.state.v)));
    V center{411.,163.},origin=center+Y*43.;
    auto orient=rz(yaw-pi*.5);
    auto point=[&](V position){V d=position-at;return origin+orient*V{d.x,-d.y}*scale;};
    constexpr RGB base=0x17242c,tint=0x57f7cd;
    rect(223,0,264,61,0xe2e5e3);
    text(start(trip.goal).label,239,30,22,night,Bold,0,-.55,1,234);
    rect(235,55,352,216,base,1,10);
    auto pass=passview::read(car);
    if(pass.active())passview::roads(pass.fix,center,at,yaw,scale,{176.,108.},43.,false,pass.trail,hasTrail(car.spec.road.layout));
    else if(stream)stream->map(center,{176.,108.},10.,at,yaw,scale,43.);
    std::vector<V> line;
    bool end=false;
    for(auto p:trip.points){
        V q=point(p),d=q-center;
        if(abs(d.x)>167.||abs(d.y)>98.){
            if(!line.empty()){
                auto a=line.back()-center;
                auto b=d-a;
                double t=1.;
                if(abs(b.x)>.01)t=min(t,(pg::sign(b.x)*167.-a.x)/b.x);
                if(abs(b.y)>.01)t=min(t,(pg::sign(b.y)*98.-a.y)/b.y);
                line.push_back(center+a+b*sat(t));
            }
            end=true;break;
        }
        line.push_back(q);
    }
    if(line.size()>1){routeStroke(line,base,15.);routeStroke(line,tint,8.);}
    if(!end&&!line.empty()){
        V q=line.back();circle(q.x,q.y,9,tint);
        circle(q.x,q.y,4,base);
    }
    circle(origin.x,origin.y,18.,white);
    circle(origin.x,origin.y,15.,0x1969df);
    polygon({origin-Y*12,origin+V{10,8},origin+Y*4,origin+V{-10,8}},white);
    if(!car.state.ev.cut&&!trip.hint.empty())
        text(trip.hint,489,293,18,0x714218,Bold,1.,-.45,1.,134.);
    text(car.state.ev.cut?"Drive disabled":trip.arrived?"Arrived":fmt("%.0f m",std::ceil(trip.distance)),238,293,car.state.ev.cut?18.:25.,car.state.ev.cut?0xb12a26:night,Bold);
}
// Camera output is mirrored horizontally, like the three optical views.
// Paint the guides into that same rectangle at laptop and dash sizes.
void parkingView(const Car& car,Rect b,bool cabin){
    auto& a=car.state;
    auto frame=car.frame();
    V center{b.x+b.w*.5,b.y+b.h*.5};
    double scale=b.w/352.;
    double radius=9.*scale;
    rect(b.x-2,b.y-2,b.w+4,b.h+4,0x0d151a,.95,radius+2);
    if(auto issue=rear::unavailable(a)){
        text(issue,center.x,center.y,19.*scale,0xffcb70,Medium,.5);
        return;
    }
    if(!stream)return;
    stream->rearCamera(b,radius);
    parking::Path path(a);
    auto camera=rear::camera(frame);
    V front=unit(camera.target-camera.position),right=unit(cross(front,camera.up)),up=cross(right,front);
    double lens=.5*b.h/std::tan(camera.fov*.5*deg);
    auto pixel=[&](double d,double flank){
        V q=frame*path.corner(d,flank);
        q.z=a.soil.height(car.spec.road,q);
        V ray=q-camera.position;
        double depth=dot(front,ray);
        if(depth<.05)return V{0,0,-1};
        return center+V{-dot(ray,right),-dot(ray,up)}*(lens/depth);
    };
    bool guides=path.valid&&frame.r.c.z>.81&&norm(a.v)<6.95;
    if(guides){
        auto line=[&](V a,V v,RGB color,double width){
            if(a.z<0||v.z<0)return;
            V d=v-a;
            double lo=0.,hi=1.;
            auto clip=[&](double at,double delta,double low,double high){
                if(abs(delta)<1.e-7)return at>=low&&at<=high;
                double left=(low-at)/delta,right=(high-at)/delta;
                lo=max(lo,min(left,right));hi=min(hi,max(left,right));
                return lo<hi;
            };
            double rim=6.*scale;
            if(!clip(a.x,d.x,b.x+rim,b.x+b.w-rim)||!clip(a.y,d.y,b.y+rim,b.y+b.h-rim))return;
            std::vector<V> seg{a+d*lo,a+d*hi};
            stroke(seg,night,(width+1.4)*scale,.6);
            stroke(seg,color,width*scale);
        };
        for(int s:{1,-1}){
            V last=pixel(.28,s);
            for(int i=1;i<=38;i++){
                double distance=.28+(4.-.28)*i/38.;
                V next=pixel(distance,s);
                line(last,next,distance<.8?0xff6548:distance<1.6?0xffc241:0xf4f8fa,2.4);
                last=next;
            }
        }
        // Marks are distances traveled by the center of the rear axle.
        // Leave the middle of the lane visible even at very short range.
        for(int i=0;i<4;i++){
            double d=std::array{.5,1.,2.,4.}[i];
            RGB color=i==0?0xff6548:i==1?0xffc241:0xf4f8fa;
            for(int s:{-1,1})line(pixel(d,s),pixel(d,s*.71),color,2.9);
            V q=pixel(d,0);
            if(i<3&&q.z>=0&&abs(q.x-center.x)<b.w*.5-29*scale&&
               q.y>b.y+42.*scale&&q.y<b.y+b.h-14.*scale){
                rect(q.x-20.*scale,q.y-9.*scale,40.*scale,18.*scale,night,.84,5.*scale);
                text(i==0?"0.5 m":i==1?"1 m":"2 m",q.x,q.y,13.*scale,color,Bold,.5);
            }
        }
    }
    if(guides){
        auto reading=parking::sweep(car,path);
        if(reading.close()){
            // Give the center line the same priority as either side.
            // These are estimates to pressure samples on the rear cover.
            // A rough 5 cm increment avoids suggesting survey precision.
            double dist=reading.gap();
            RGB tint=dist<.50?0xff7357:dist<1.?0xffcc56:ice;
            int cm=5*int(std::round(dist*20.));
            double x=b.x+b.w-8*scale,y=b.y+8*scale;
            rect(x-136*scale,y,136*scale,26*scale,night,.91,6*scale);
            text(cm<=5?"STOP":fmt("%d cm",cm),x-37*scale,y+13*scale,16*scale,tint,Bold,.5);
            for(int i=0;i<3;i++){
                double gap=reading.distance[i];
                rect(x+(-128+i*19)*scale,y+10*scale,16*scale,6*scale,
                     gap>=parking::range?0x57616a:gap<.5?0xff7357:gap<1.?0xffcc56:ice,1,2*scale);
            }
        }
    }
    if(!cabin){
        border(b.x,b.y,b.w,b.h,0xe5ede9,.68,radius,1.);
        rect(b.x+9,b.y+9,88.,24.,night,.9,5.);
        text("REAR",b.x+32,b.y+21,13.,white,Bold);
        circle(b.x+21,b.y+21,4.,ice);
        if(!guides){
            rect(b.x+b.w-119,b.y+9,110.,24.,night,.9,5.);
            text("Guides off",b.x+b.w-64,b.y+21,14.,white,Medium,.5);
        }
    }
}
void instrumentLayer(const Game& g,int page,const CabinRoute* trip,bool backing,pace::Mode notes){
    auto& c=g.shown();auto& a=c.state;
    if(g.blind()||page<0||page>5)page=0;
    int gear=g.reviewing||g.lab?a.inputs.gear:g.gear;
    int index=a.inputs.park>.4&&norm(a.v)<.5?0:gear<0?1:gear>0?3:2;
    double x=54+39*index;
    rect(x-16,9,32,30,index==1?0xc3781c:0x161b1f,1,10);
    text(string(1,"PRND"[index]),x,24,19,white,Bold,.5);
    text(fmt("%d",int(norm(a.v)*3.6+.5)),112,85,80,0x14171b,Digits,.5,-3);
    if(a.ev.dc>0)rect(72,156,133*sat(a.ev.dc/356000.),4,night,1,2);
    else{double w=54*sat(-a.ev.dc/94000.);rect(72-w,156,w,4,0x259c6b,1,2);}
    dashCar(a,g.blind(),page==1);
    if(a.inputs.brake>.09||a.ev.regen>1630)for(int s:{1,-1})rect(106+s*18,287,12,6,0xff293a,1,2);
    uint32_t signal=a.lighting.flash(a.clock);
    for(int s:{-1,1})if(signal&(s<0?Controls::LeftTurn:Controls::RightTurn)){
        V t{112.+s*73.,220.},d=X*s;
        polygon({t+d*16,t+Y*12,t+Y*5,t-d*13+Y*5,t-d*13-Y*5,t-Y*5,t-Y*12},0x139561);
        for(double yy:{198.,287.})rect(106+s*18,yy,12,6,0xf19517,1,2);
    }
    bool loopMode=loop::contains(g.loc)&&archOpen(c.spec.road)&&arch::paved(a.body.p);
    bool worksMode=works::contains(g.loc)&&!a.bridges.closed&&tilt::bounds(a.body.p,60.);
    auto pass=passview::read(c);
    if(page)instruments(a,page,c.spec.road.weather==Weather::Downpour);
    else if(backing){
        rect(223,0,264,60,0xe2e5e3);
        text("Rear camera",239,30,22,night,Bold);
        parkingView(c,{235,55,352,216},true);
        text(a.ev.cut?"Drive disabled":"Check surroundings",239,293,18,a.ev.cut?0xb12a26:night,Medium);
    }
    else if(trip)routeDisplay(c,*trip);
    else if(worksMode)bridgeDisplay(c,works::index(g.loc));
    else if(loopMode)loopDisplay(c);
    else if(pass.active())passDisplay(c,pass,g.reviewing?nullptr:pass.trail?&g.gravel:&g.summit,notes);
    else{
        V p=dashMap(c.frame().p);
        circle(p.x,p.y,13,white);circle(p.x,p.y,11,0x1767de);
        V h=c.frame().r.a;V d=unit({h.x,-h.y,0},X),v=left(d);
        polygon({p+d*8,p-d*5+v*5,p-d*2,p-d*5-v*5},white);
    }
    if((!backing&&!trip&&!pass.active())||page)text(a.ev.cut?"Drive disabled":g.lab?"Impact test":(loopMode||worksMode)?start(g.loc).label:modeName(g.mode),240,292,18,a.ev.cut?0xb12a26:night,Bold,0,0,1,208);
    text(fmt("%.0f kW",a.ev.dc*.001),580,292,19,a.ev.dc< -500?0x177856:night,Digits,1);
    double charge=sat(a.ev.soc);
    text(fmt("%d%%",int(charge*100+.5)),535,30,19,page?white:night,Digits,1);
    border(544,21,34,18,page?muted:0x495158,1,4,1.7);
    rect(580,26,3,7,page?muted:0x495158);rect(547,24,28*charge,12,charge<.1?0xd85a2c:0x3c9f69,1,2);
}
void drawDisplay(Bitmap& map,const Game& g){
    displayFace(map);
    map.draw([&]{
        Scope scale(0,0,map.width/600.);
        instrumentLayer(g,0);
    },false);
}
}

